#!/bin/sh
# Download R08 Twin, install it for this user, and add it to the desktop's menu. Run it again to update.
#
#   curl -fsSL https://github.com/benjimonjo/r08-twin-linux/releases/latest/download/install.sh | sh
#
# Options, after "sh -s --" if the script comes from curl:
#   v0.1.0         Install this version instead of the latest
#   --file FILE    Install this package instead of downloading one
#   --uninstall    Remove the app and its menu entry; settings stay
set -eu

REPO=https://github.com/benjimonjo/r08-twin-linux
# Not "r08-twin": the Python app's installer uses that name.
NAME=r08-twin-rust

say() { printf '%s\n' "$*"; }
die() { printf 'R08 Twin: %s\n' "$*" >&2; exit 1; }
need() { command -v "$1" >/dev/null 2>&1 || die "this needs \"$1\". Please install it and try again."; }

as_root() {
    say "Running: $*"
    if [ "$(id -u)" = 0 ]; then
        "$@"
    else
        need sudo
        sudo "$@"
    fi
}

missing_libraries() { LC_ALL=C ldd "$1" 2>&1 | grep 'not found' || true; }

has_font() {
    [ -n "$(find /usr/share/fonts /usr/local/share/fonts \
        \( -name DejaVuSans.ttf -o -name LiberationSans-Regular.ttf \) 2>/dev/null | head -n 1)" ]
}

install_packages() {
    say "Installing the libraries and the font that the app needs."
    if command -v pacman >/dev/null 2>&1; then
        as_root pacman -S --needed --noconfirm libpipewire ttf-dejavu
    elif command -v dnf >/dev/null 2>&1; then
        as_root dnf install -y pipewire-libs dejavu-sans-fonts
    elif command -v apt-get >/dev/null 2>&1; then
        as_root apt-get update
        if apt-cache show libpipewire-0.3-0t64 >/dev/null 2>&1; then pipewire=libpipewire-0.3-0t64; else pipewire=libpipewire-0.3-0; fi
        as_root apt-get install -y "$pipewire" fonts-dejavu-core
    elif command -v zypper >/dev/null 2>&1; then
        as_root zypper --non-interactive install libpipewire-0_3-0 dejavu-fonts
    else
        return 1
    fi </dev/null
}

refresh_menu() {
    if command -v update-desktop-database >/dev/null 2>&1; then
        update-desktop-database "$data/applications" >/dev/null 2>&1 || true
    fi
}

uninstall() {
    rm -rf "${app:?}"
    if [ -L "$link" ]; then rm -f "$link"; fi
    rm -f "$data/applications/$NAME.desktop" "$data/icons/hicolor/scalable/apps/$NAME.svg" \
        "$data/icons/hicolor/256x256/apps/$NAME.png"
    refresh_menu
    say "Removed R08 Twin. Your settings are still in ~/.config/r08-twin."
}

# Everything is in functions, so that a download that breaks off runs nothing.
main() {
    version='' file='' remove=''
    while [ $# -gt 0 ]; do
        case $1 in
            --uninstall) remove=1 ;;
            --file) [ $# -ge 2 ] || die "--file needs a package"; file=$2; shift ;;
            v[0-9]*) version=$1 ;;
            *) die "unknown option $1" ;;
        esac
        shift
    done

    [ -z "${SUDO_USER:-}" ] || die "run this without sudo. It installs for your own user and asks for the password if needed."
    [ -n "${HOME:-}" ] || die "HOME is not set"
    case ${XDG_DATA_HOME:-} in
        /*) data=$XDG_DATA_HOME ;;
        *) data=$HOME/.local/share ;;
    esac
    app=$data/$NAME
    link=$HOME/.local/bin/$NAME
    if [ -n "$remove" ]; then uninstall; return; fi

    [ "$(uname -s) $(uname -m)" = "Linux x86_64" ] || die "there are only packages for Linux on x86-64."
    need tar; need gzip; need ldd

    mkdir -p "$data" "$HOME/.local/bin"
    # Next to the final place, so that moving it there is one step.
    tmp=$(mktemp -d "$data/.$NAME.XXXXXX")
    trap 'rm -rf "$tmp"' EXIT
    trap 'exit 1' HUP INT TERM

    if [ -z "$file" ]; then
        need curl; need sha256sum
        if [ -z "$version" ]; then
            # The address of the latest release leads to the one with its version.
            version=$(curl -fsSL -o /dev/null -w '%{url_effective}' "$REPO/releases/latest") || die "could not reach GitHub."
            version=${version##*/}
            case $version in v[0-9]*) ;; *) die "could not find the latest release." ;; esac
        fi
        package=r08-twin-$version-x86_64.tar.gz
        say "Downloading R08 Twin $version"
        for f in "$package" "$package.sha256"; do
            curl -fSL --retry 3 --progress-bar -o "$tmp/$f" "$REPO/releases/download/$version/$f" ||
                die "could not download $f."
        done
        (cd "$tmp" && sha256sum -c "$package.sha256" >/dev/null) || die "the download is damaged. Please try again."
        file=$tmp/$package
    fi
    mkdir "$tmp/app"
    tar -xzf "$file" -C "$tmp/app" --strip-components=1 --no-same-owner
    [ -x "$tmp/app/r08-twin" ] || die "$file is not an R08 Twin package."

    if [ -n "$(missing_libraries "$tmp/app/r08-twin")" ] || ! has_font; then
        install_packages || say "Could not install the packages."
        missing=$(missing_libraries "$tmp/app/r08-twin")
        if [ -n "$missing" ]; then
            say "$missing" >&2
            die "nothing was installed, as these are missing. The app needs PipeWire and a distribution at least as new as Debian 13 or Ubuntu 24.04."
        fi
        has_font || say "Note: without the DejaVu Sans or Liberation Sans font, the app may misread numbers at first."
    fi

    if [ -e "$app" ]; then mv "$app" "$tmp/old"; fi
    if ! mv "$tmp/app" "$app"; then
        if [ -e "$tmp/old" ]; then mv "$tmp/old" "$app"; fi
        die "could not write to $app."
    fi
    ln -sf "$app/r08-twin" "$link"
    "$app/r08-twin" --install >/dev/null || die "could not add the menu entry."
    refresh_menu

    say ""
    say "Installed. Open \"R08 Twin\" from your menu, or run $link"
    say "If it was open, close it and start it again."
    say "To read the stream and press buttons through Discord, see $app/equicord-plugin/README.md"
}

main "$@"
