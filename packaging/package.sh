#!/bin/sh
# Package target/release/r08-twin for each kind of distribution, into dist/:
#
#   r08-twin-LABEL-x86_64.tar.gz       for install.sh, per user, and for the Arch package
#   r08-twin_VERSION_amd64.deb          Debian, Ubuntu, Mint, Pop!_OS            (needs dpkg-deb)
#   r08-twin-VERSION-RELEASE.x86_64.rpm Fedora, openSUSE                          (needs rpmbuild)
#   R08_Twin-LABEL-x86_64.AppImage      anything else                             (needs $APPIMAGETOOL)
#
# Usage: packaging/package.sh LABEL     LABEL is a tag such as v0.1.4, or a commit for test builds.
# A package whose tool is missing is left out. The Arch package is made from the tarball by packaging/arch/PKGBUILD.
set -eu

label=${1:?usage: packaging/package.sh LABEL}
cd "$(dirname "$0")/.."
bin=target/release/r08-twin
[ -x "$bin" ] || { echo "build first: cargo build --release --features static-sdl" >&2; exit 1; }

cargo_version=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -n 1)
case $label in
    v*) version=$cargo_version release=1 ;;
    *) version=$cargo_version+git$label release=0.git$label ;;
esac
# The newest glibc symbol the program uses is the oldest glibc it runs on.
glibc=$(objdump -T "$bin" | grep -o 'GLIBC_[0-9.]*' | cut -d_ -f2 | sort -uV | tail -n 1)
name=r08-twin-$label-x86_64
rm -rf dist
mkdir -p dist
# The Sunbird capture plugin as sunbird-plugin/native/build.sh made it, with its library, which goes to the release
# beside the packages so that Sunbird can download it. Without that build, the plugin as it is, which does nothing.
capture=sunbird-plugin/r08-twin-capture.js
if [ -f target/native/out/r08-twin-capture.js ]; then
    capture=target/native/out/r08-twin-capture.js
    cp target/native/out/r08-twin-capture-linux-x86_64.so dist/
fi
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

# The files of an installation below /usr, in $1.
stage() {
    install -Dm755 "$bin" "$1/usr/bin/r08-twin"
    install -Dm644 packaging/r08-twin-rust.desktop "$1/usr/share/applications/r08-twin-rust.desktop"
    install -Dm644 assets/logo/r08-twin.svg "$1/usr/share/icons/hicolor/scalable/apps/r08-twin-rust.svg"
    install -Dm644 assets/logo/r08-twin.png "$1/usr/share/icons/hicolor/256x256/apps/r08-twin-rust.png"
    install -Dm644 README.md "$1/usr/share/doc/r08-twin/README.md"
    install -Dm644 LICENSE "$1/usr/share/licenses/r08-twin/LICENSE"
    install -Dm644 assets/controllers/LICENSE "$1/usr/share/licenses/r08-twin/LICENSE-controller-pictures"
    install -Dm644 assets/fonts/LICENSE "$1/usr/share/licenses/r08-twin/LICENSE-DejaVu-font"
    plugin=$1/usr/share/r08-twin/equicord-plugin
    install -Dm755 equicord-plugin/install.sh "$plugin/install.sh"
    install -Dm644 equicord-plugin/README.md "$plugin/README.md"
    install -Dm644 -t "$plugin/r08Twin" equicord-plugin/r08Twin/*
    install -Dm644 -t "$1/usr/share/r08-twin/sunbird-plugin" sunbird-plugin/r08-twin.js sunbird-plugin/README.md
    install -Dm644 "$capture" "$1/usr/share/r08-twin/sunbird-plugin/r08-twin-capture.js"
}

# The tarball, as install.sh and the Arch package expect it.
make_tarball() {
    t=$work/$name
    mkdir -p "$t/equicord-plugin/r08Twin" "$t/sunbird-plugin" "$t/share"
    install -m755 "$bin" "$t/"
    install -m644 README.md "$t/"
    install -m644 LICENSE "$t/"
    install -m644 assets/controllers/LICENSE "$t/LICENSE-controller-pictures"
    install -m644 assets/fonts/LICENSE "$t/LICENSE-DejaVu-font"
    install -m755 equicord-plugin/install.sh "$t/equicord-plugin/"
    install -m644 equicord-plugin/README.md "$t/equicord-plugin/"
    install -m644 equicord-plugin/r08Twin/* "$t/equicord-plugin/r08Twin/"
    install -m644 sunbird-plugin/r08-twin.js sunbird-plugin/README.md "$t/sunbird-plugin/"
    install -m644 "$capture" "$t/sunbird-plugin/r08-twin-capture.js"
    # For packages made from the tarball; install.sh lets the program write its own menu entry.
    stage "$work/root"
    cp -r "$work/root/usr/share/applications" "$work/root/usr/share/icons" "$t/share/"
    tar --owner=0 --group=0 -czf "dist/$name.tar.gz" -C "$work" "$name"
}

make_deb() {
    r=$work/deb
    stage "$r"
    mkdir -p "$r/DEBIAN"
    # Debian looks for the licence here.
    {
        printf 'Format: https://www.debian.org/doc/packaging-manuals/copyright-format/1.0/\n'
        printf 'Upstream-Name: r08-twin\nSource: https://github.com/benjimonjo/r08-twin-linux\n\n'
        printf 'Files: *\nCopyright: benjimonjo\nLicense: GPL-3.0-or-later\n'
        printf ' On Debian systems, the full text is in /usr/share/common-licenses/GPL-3.\n\n'
        printf 'Files: assets/controllers/*\nComment: The controller pictures, built into the program.\nCopyright: 2024 Al. Lopez\nLicense: MIT\n'
        printf ' See /usr/share/licenses/r08-twin/LICENSE-controller-pictures.\n'
    } >"$r/usr/share/doc/r08-twin/copyright"
    cat >"$r/DEBIAN/control" <<EOF
Package: r08-twin
Version: $version
Architecture: amd64
Maintainer: benjimonjo <benjimonjo@users.noreply.github.com>
Installed-Size: $(du -sk "$r/usr" | cut -f1)
Depends: libc6 (>= $glibc), libgcc-s1, libpipewire-0.3-0t64 | libpipewire-0.3-0, fonts-dejavu-core | fonts-liberation2 | fonts-liberation
Recommends: xdg-desktop-portal
Section: utils
Priority: optional
Homepage: https://github.com/benjimonjo/r08-twin-linux
Description: Live 3D twin and jog-panel guide for the R08 robot stream
 Reads the Position/Angle table off the robot stream, shows a live 3D twin, works out
 the fewest jog-panel presses to a target pose, and checks every move against the read-out.
EOF
    dpkg-deb --root-owner-group -Zxz --build "$r" "dist/r08-twin_${version}_amd64.deb" >/dev/null
}

make_rpm() {
    top=$work/rpm
    stage "$top/root"
    rpmbuild -bb packaging/r08-twin.spec --quiet \
        --define "_topdir $top" --define "_rpmdir $PWD/dist" --define "_build_name_fmt %%{NAME}-%%{VERSION}-%%{RELEASE}.%%{ARCH}.rpm" \
        --define "stage $top/root" --define "pkg_version $(echo "$version" | tr + _)" --define "pkg_release $release"
}

make_appimage() {
    a=$work/R08_Twin.AppDir
    stage "$a"
    # For systems that have neither DejaVu Sans nor Liberation Sans; the digit reader looks for it here.
    install -Dm644 /usr/share/fonts/truetype/dejavu/DejaVuSans.ttf "$a/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    install -Dm644 /usr/share/doc/fonts-dejavu-core/copyright "$a/usr/share/doc/fonts-dejavu/copyright"
    cp packaging/r08-twin-rust.desktop "$a/"
    cp assets/logo/r08-twin.png "$a/r08-twin-rust.png"
    ln -s usr/bin/r08-twin "$a/AppRun"
    ARCH=x86_64 "$APPIMAGETOOL" --appimage-extract-and-run --no-appstream "$a" "dist/R08_Twin-$label-x86_64.AppImage" >/dev/null
}

make_tarball
if command -v dpkg-deb >/dev/null; then make_deb; else echo "no dpkg-deb: no .deb" >&2; fi
if command -v rpmbuild >/dev/null; then make_rpm; else echo "no rpmbuild: no .rpm" >&2; fi
if [ -n "${APPIMAGETOOL:-}" ]; then make_appimage; else echo "no \$APPIMAGETOOL: no AppImage" >&2; fi
cp install.sh dist/
(cd dist && sha256sum "$name.tar.gz" >"$name.tar.gz.sha256" && sha256sum -- * >"$work/SHA256SUMS")
mv "$work/SHA256SUMS" dist/
ls -l dist
