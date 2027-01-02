#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
freecad_lib=${FREECAD_LIB:-/Applications/FreeCAD.app/Contents/Resources/lib}
freecad_python=${FREECAD_PYTHON:-/Applications/FreeCAD.app/Contents/Resources/bin/python}
PYTHONPATH="$here:$freecad_lib${PYTHONPATH:+:$PYTHONPATH}" "$freecad_python" "-c" 'from export_cad import main; main()' "$@"
