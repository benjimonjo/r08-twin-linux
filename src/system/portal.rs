//! Screen sharing on Wayland: the desktop's ScreenCast portal asks the user what to share and sends the picture over
//! PipeWire. Linux only.
use crate::capture::{Shared, copy_frame};
use crate::reader::Frame;
use anyhow::{Context, Result, bail};
use ashpd::desktop::PersistMode;
use ashpd::desktop::screencast::{CursorMode, Screencast, SelectSourcesOptions, SourceType};
use pipewire as pw;
use pw::spa;
use spa::param::ParamType;
use spa::param::format::{FormatProperties, MediaSubtype, MediaType};
use spa::param::video::{VideoFormat, VideoInfoRaw};
use spa::pod::{Object, Pod, Property, Value, object, property};
use spa::utils::{Choice, ChoiceEnum, ChoiceFlags, Fraction, Id, Rectangle, SpaTypes};
use std::cell::RefCell;
use std::os::fd::OwnedFd;
use std::rc::Rc;
use std::sync::Arc;

/// Ask the desktop what to share, then show it until the share ends.
pub(crate) async fn share(s: &Arc<Shared>, token: Option<&str>) -> Result<()> {
    let portal = Screencast::new().await.context("the desktop has no screen sharing portal")?;
    let session = portal.create_session(Default::default()).await?;
    portal
        .select_sources(
            &session,
            SelectSourcesOptions::default()
                .set_cursor_mode(CursorMode::HIDDEN)
                .set_sources(SourceType::MONITOR | SourceType::WINDOW)
                .set_multiple(false)
                .set_persist_mode(PersistMode::ExplicitlyRevoked)
                .set_restore_token(token),
        )
        .await?;
    let streams =
        portal.start(&session, None, Default::default()).await?.response().context("screen sharing was not allowed")?;
    *s.token.lock().unwrap() = streams.restore_token().map(str::to_owned);
    let node = streams.streams().first().context("nothing was selected to share")?.pipe_wire_node_id();
    let fd = portal.open_pipe_wire_remote(&session, Default::default()).await?;

    let played = play(s, Some(fd), node);
    let _ = session.close().await;
    played
}

/// Byte positions of blue, green and red in a pixel, and its size.
fn layout(f: VideoFormat) -> Option<([usize; 3], usize)> {
    Some(match f {
        VideoFormat::BGRx | VideoFormat::BGRA => ([0, 1, 2], 4),
        VideoFormat::RGBx | VideoFormat::RGBA => ([2, 1, 0], 4),
        VideoFormat::xRGB | VideoFormat::ARGB => ([3, 2, 1], 4),
        VideoFormat::xBGR | VideoFormat::ABGR => ([1, 2, 3], 4),
        VideoFormat::BGR => ([0, 1, 2], 3),
        VideoFormat::RGB => ([2, 1, 0], 3),
        _ => return None,
    })
}

fn pod(object: Object) -> Result<Vec<u8>> {
    let out = spa::pod::serialize::PodSerializer::serialize(std::io::Cursor::new(Vec::new()), &Value::Object(object));
    Ok(out.context("could not describe the picture format")?.0.into_inner())
}

/// The pictures we can read. Without a "modifier" the desktop sends plain memory, not graphics card buffers.
fn wanted_format(limit_rate: bool) -> Object {
    let mut o = object!(
        SpaTypes::ObjectParamFormat,
        ParamType::EnumFormat,
        property!(FormatProperties::MediaType, Id, MediaType::Video),
        property!(FormatProperties::MediaSubtype, Id, MediaSubtype::Raw),
        property!(
            FormatProperties::VideoFormat,
            Choice,
            Enum,
            Id,
            VideoFormat::BGRx,
            VideoFormat::BGRx,
            VideoFormat::BGRA,
            VideoFormat::RGBx,
            VideoFormat::RGBA,
            VideoFormat::xRGB,
            VideoFormat::ARGB,
            VideoFormat::xBGR,
            VideoFormat::ABGR,
            VideoFormat::BGR,
            VideoFormat::RGB,
        ),
        property!(
            FormatProperties::VideoSize,
            Choice,
            Range,
            Rectangle,
            Rectangle { width: 1920, height: 1080 },
            Rectangle { width: 1, height: 1 },
            Rectangle { width: 16384, height: 16384 }
        ),
        property!(
            FormatProperties::VideoFramerate,
            Choice,
            Range,
            Fraction,
            Fraction { num: 30, denom: 1 },
            Fraction { num: 0, denom: 1 },
            Fraction { num: 1000, denom: 1 }
        ),
    );
    if limit_rate {
        o.properties.push(property!(
            FormatProperties::VideoMaxFramerate,
            Choice,
            Range,
            Fraction,
            Fraction { num: 30, denom: 1 },
            Fraction { num: 1, denom: 1 },
            Fraction { num: 30, denom: 1 }
        ));
    }
    o
}

/// Ask for buffers in ordinary memory, and for the part of the picture that a shared window fills.
fn wanted_buffers() -> [Object; 2] {
    let memory = (1 << spa::sys::SPA_DATA_MemPtr) | (1 << spa::sys::SPA_DATA_MemFd);
    let kinds = Choice(ChoiceFlags::empty(), ChoiceEnum::Flags { default: memory, flags: vec![] });
    [
        Object {
            type_: SpaTypes::ObjectParamBuffers.as_raw(),
            id: ParamType::Buffers.as_raw(),
            properties: vec![Property::new(
                spa::sys::SPA_PARAM_BUFFERS_dataType,
                Value::Choice(spa::pod::ChoiceValue::Int(kinds)),
            )],
        },
        Object {
            type_: SpaTypes::ObjectParamMeta.as_raw(),
            id: ParamType::Meta.as_raw(),
            properties: vec![
                Property::new(spa::sys::SPA_PARAM_META_type, Value::Id(Id(spa::sys::SPA_META_VideoCrop))),
                Property::new(spa::sys::SPA_PARAM_META_size, Value::Int(size_of::<spa::sys::spa_meta_region>() as i32)),
            ],
        },
    ]
}

fn read_buffer(buffer: &mut pw::buffer::Buffer, info: &VideoInfoRaw) -> Option<Frame> {
    use spa::buffer::{ChunkFlags, meta::MetaVideoCrop};
    let (w, h) = (info.size().width as usize, info.size().height as usize);
    let crop = buffer.find_meta::<MetaVideoCrop>().map(|m| m.meta_region()).filter(|r| r.is_valid());
    let part = crop.map_or([0, 0, w, h], |r| {
        let (x, y) = ((r.position().x.max(0) as usize).min(w), (r.position().y.max(0) as usize).min(h));
        [x, y, (r.size().width as usize).min(w - x), (r.size().height as usize).min(h - y)]
    });
    let layout = layout(info.format())?;
    let data = buffer.datas_mut().first_mut()?;
    let chunk = data.chunk();
    // Desktops send empty buffers when only the mouse pointer moved.
    if chunk.size() == 0 || chunk.flags().contains(ChunkFlags::CORRUPTED) {
        return None;
    }
    let (offset, stride) = (chunk.offset() as usize, chunk.stride());
    let stride = if stride > 0 { stride as usize } else { w * layout.1 };
    copy_frame(data.data()?.get(offset..)?, stride, layout, part)
}

/// Receive the PipeWire node's pictures until the share ends or [`Capture`] is dropped.
fn play(s: &Arc<Shared>, remote: Option<OwnedFd>, node: u32) -> Result<()> {
    pw::init();
    let main = pw::main_loop::MainLoopRc::new(None)?;
    let context = pw::context::ContextRc::new(&main, None)?;
    let core = match remote {
        Some(fd) => context.connect_fd_rc(fd, None),
        None => context.connect_rc(None),
    }
    .context("could not connect to PipeWire")?;

    // Why the share is over.
    let ended: Rc<RefCell<Option<String>>> = Rc::default();
    let end = |e: &Rc<RefCell<Option<String>>>, why: String| _ = e.borrow_mut().get_or_insert(why);
    let e = ended.clone();
    let _core_events = core
        .add_listener_local()
        .error(move |id, _, _, message| {
            if id == pw::core::PW_ID_CORE {
                end(&e, format!("PipeWire: {message}"));
            }
        })
        .register();
    // A still picture sends nothing, so silence does not tell us that the window was closed. This does.
    let registry = core.get_registry_rc()?;
    let e = ended.clone();
    let _globals = registry
        .add_listener_local()
        .global_remove(move |id| {
            if id == node {
                end(&e, "the screen share ended".into());
            }
        })
        .register();

    let stream = pw::stream::StreamBox::new(
        &core,
        "r08-twin",
        pw::properties::properties! {
            *pw::keys::MEDIA_TYPE => "Video",
            *pw::keys::MEDIA_CATEGORY => "Capture",
            *pw::keys::MEDIA_ROLE => "Screen",
        },
    )?;
    let (e, out) = (ended.clone(), s.clone());
    let _events = stream
        .add_local_listener_with_user_data(None::<VideoInfoRaw>)
        .state_changed(move |_, _, old, new| match new {
            pw::stream::StreamState::Error(why) => end(&e, format!("screen share stopped: {why}")),
            pw::stream::StreamState::Unconnected if old != pw::stream::StreamState::Connecting => {
                end(&e, "the screen share ended".into())
            }
            _ => {}
        })
        .param_changed(|stream, info, id, param| {
            if id != ParamType::Format.as_raw() {
                return;
            }
            let mut new = VideoInfoRaw::default();
            *info = param.and_then(|p| new.parse(p).ok()).map(|_| new);
            if info.is_some()
                && let Ok(bytes) = wanted_buffers().into_iter().map(pod).collect::<Result<Vec<_>>>()
            {
                let mut params: Vec<&Pod> = bytes.iter().filter_map(|b| Pod::from_bytes(b)).collect();
                let _ = stream.update_params(&mut params);
            }
        })
        .process(move |stream, info| {
            let mut newest = None;
            while let Some(mut buffer) = stream.dequeue_buffer() {
                newest = info.as_ref().and_then(|i| read_buffer(&mut buffer, i)).or(newest);
            }
            if newest.is_some() {
                out.publish(newest);
            }
        })
        .register()?;

    // Not every desktop knows the frame rate limit, so there is also a version without it.
    let formats = [pod(wanted_format(true))?, pod(wanted_format(false))?];
    let mut params: Vec<&Pod> = formats.iter().filter_map(|b| Pod::from_bytes(b)).collect();
    use pw::stream::StreamFlags as F;
    stream
        .connect(
            spa::utils::Direction::Input,
            Some(node),
            F::AUTOCONNECT | F::MAP_BUFFERS | F::DONT_RECONNECT,
            &mut params,
        )
        .context("could not start the screen share stream")?;
    while !s.stopped() {
        main.loop_().iterate(pw::loop_::Timeout::Finite(std::time::Duration::from_millis(200)));
        if let Some(why) = ended.borrow_mut().take() {
            bail!(why);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn copies_every_byte_order_with_padding_and_crop() {
        for f in [
            VideoFormat::BGRx,
            VideoFormat::RGBA,
            VideoFormat::xRGB,
            VideoFormat::ABGR,
            VideoFormat::BGR,
            VideoFormat::RGB,
        ] {
            let (order, size) = layout(f).unwrap();
            // 3 x 2 pixels with 5 bytes of padding; each pixel is (10 x, 20 y, 30).
            let stride = 3 * size + 5;
            let mut data = vec![77; stride * 2];
            for (x, y) in (0..3).flat_map(|x| [(x, 0), (x, 1)]) {
                let p = &mut data[y * stride + x * size..][..size];
                (p[order[2]], p[order[1]], p[order[0]]) = (10 * x as u8, 20 * y as u8, 30);
            }
            let f = copy_frame(&data, stride, (order, size), [1, 1, 2, 1]).unwrap();
            assert_eq!((f.w, f.h, f.bgra.len()), (2, 1, 8));
            assert_eq!((f.pixel(0, 0), f.pixel(1, 0)), ([10, 20, 30], [20, 20, 30]));
            // Anything that does not fit is refused.
            assert!(copy_frame(&data, stride, (order, size), [0, 0, 3, 3]).is_none());
            assert!(copy_frame(&data, 2 * size, (order, size), [0, 0, 3, 1]).is_none());
        }
        assert!(layout(VideoFormat::NV12).is_none());
    }

    /// Needs PipeWire and GStreamer's tools: `cargo test pipewire -- --ignored`
    #[test]
    #[ignore]
    fn receives_from_pipewire_and_notices_the_end() {
        use std::process::{Command, Stdio};
        use std::time::{Duration, Instant};
        for format in ["BGRx", "RGBA", "RGB"] {
            let name = format!("r08-test-{}-{format}", std::process::id());
            let caps = format!("video/x-raw,format={format},width=322,height=50,framerate=60/1");
            let props = format!("stream-properties=props,media.class=Video/Source,node.name={name}");
            let mut source = Command::new("gst-launch-1.0")
                .args(["-q", "videotestsrc", "pattern=red", "is-live=true", "!", &caps, "!", "pipewiresink"])
                .args(["mode=provide", &props])
                .stdout(Stdio::null())
                .spawn()
                .unwrap();
            let t = Instant::now();
            let node = loop {
                assert!(t.elapsed() < Duration::from_secs(10), "no test source");
                std::thread::sleep(Duration::from_millis(200));
                let dump = Command::new("pw-dump").output().unwrap().stdout;
                let all: serde_json::Value = serde_json::from_slice(&dump).unwrap_or_default();
                let found = all.as_array().into_iter().flatten().find(|o| o["info"]["props"]["node.name"] == name);
                if let Some(id) = found.and_then(|o| o["id"].as_u64()) {
                    break id as u32;
                }
            };
            let s = Shared::new(None, crate::capture::CaptureState::Asking);
            let s2 = s.clone();
            let player = std::thread::spawn(move || play(&s2, None, node));
            let t = Instant::now();
            let f = loop {
                if let Some(f) = s.frame.lock().unwrap().clone() {
                    break f;
                }
                assert!(t.elapsed() < Duration::from_secs(5) && !player.is_finished(), "no picture for {format}");
                std::thread::sleep(Duration::from_millis(20));
            };
            assert_eq!((f.w, f.h), (322, 50));
            assert_eq!((f.pixel(0, 0), f.pixel(321, 49)), ([255, 0, 0], [255, 0, 0]));
            source.kill().unwrap();
            source.wait().unwrap();
            let t = Instant::now();
            while !player.is_finished() {
                assert!(t.elapsed() < Duration::from_secs(3), "did not notice the end");
                std::thread::sleep(Duration::from_millis(20));
            }
            eprintln!("{format}: {:#}", player.join().unwrap().unwrap_err());
        }
    }
}
