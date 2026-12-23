Vision Guidance Studio @VERSION@
================================

Simulates a robot arm that is guided by cameras, and shows every run in your browser.
It needs no installation and no internet connection. It never moves a real robot.

START

  Linux     ./vg-server
  macOS     xattr -dr com.apple.quarantine .     (once, in this folder, see below)
            ./vg-server
  Windows   double-click vg-server.exe, or start it in a terminal

Then open http://127.0.0.1:8787 and choose a scenario with the button in the header.
Stop the server with Ctrl+C.

The program is not signed. macOS refuses to open it until the command above removes the
download mark. Windows may show "Windows protected your PC": choose "More info", then
"Run anyway".

Keep vg-server next to the folders "web" and "assets". A symbolic link to it works.
On Linux it needs glibc 2.35 or newer (Ubuntu 22.04, Debian 12, Fedora 36).

OPTIONS

  --port 9000                  use another port
  --cell-dir <folder>          offer your own robot cells: the folder holds "cells" and the
                               robots they name, like the folder "assets"
  --workpiece-dir <folder>     offer your own 3D parts in the Editor
  --help                       all options

The server answers only this computer. It has no login, so read --help before you open it
to a network.

"Live inference" in the Vision Lab needs a separate Python program that is not included.
All other pages work without it.

SOURCE AND LICENCES

  https://github.com/VitalyVorobyev/vision-guidance
  MIT or Apache-2.0, at your option. The folder "licenses" holds the licences of the
  software, fonts, robot models and data included here.
