# Wraps the program that packaging/package.sh staged in %{stage}; nothing is compiled here.
Name:           r08-twin
Version:        %{pkg_version}
Release:        %{pkg_release}
Summary:        Live 3D twin and jog-panel guide for the R08 robot stream
License:        GPL-3.0-or-later AND MIT
URL:            https://github.com/benjimonjo/r08-twin-linux
ExclusiveArch:  x86_64
# The libraries (libpipewire, glibc) are found in the program. Fedora and openSUSE both name fonts like this.
Requires:       font(dejavusans)
Recommends:     xdg-desktop-portal

%global debug_package %{nil}
%global __os_install_post %{nil}

%description
Reads the Position/Angle table off the robot stream, shows a live 3D twin, works out the fewest jog-panel presses to a
target pose, and checks every move against the read-out.

%install
cp -a %{stage}/. %{buildroot}/

%files
/usr/bin/r08-twin
/usr/share/applications/r08-twin-rust.desktop
/usr/share/icons/hicolor/scalable/apps/r08-twin-rust.svg
/usr/share/icons/hicolor/256x256/apps/r08-twin-rust.png
/usr/share/doc/r08-twin
/usr/share/licenses/r08-twin
/usr/share/r08-twin
