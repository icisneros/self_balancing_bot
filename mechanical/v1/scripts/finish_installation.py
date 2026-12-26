"""Run in FreeCAD GUI Python to set or verify installed hardware appearance."""
def main():
    import FreeCAD as App
    import FreeCADGui as Gui
    import sys
    from pathlib import Path
    Gui.showMainWindow()
    folder = Path(__file__).resolve().parents[1]/'assembly'
    verify = '--verify' in sys.argv
    full = App.openDocument(str(folder/'V1_Full.FCStd'))
    alt = App.openDocument(str(folder/'V1_FastenersAsFound.FCStd'))
    wiring = full.WireSpace.LinkedObject.Document
    for doc in (alt,full.Fasteners.LinkedObject.Document,wiring,full):
        for o in doc.Objects:
            if doc != full and hasattr(o,'Finish'):
                rgb = tuple(i/255. for i in bytes.fromhex(o.Finish))
                if not verify:
                    o.ViewObject.ShapeColor = rgb
                    if doc == wiring:
                        o.ViewObject.Transparency = 62
                assert all(abs(a-b)<.01 for a,b in zip(o.ViewObject.ShapeColor,rgb))
            if hasattr(o,'Finish') or o.TypeId in ('App::Link','App::Part'):
                if not verify:
                    o.Visibility = True
                assert o.Visibility and o.ViewObject.Visibility
        doc.recompute()
        if not verify:
            doc.save()
    assert full.Chassis.LinkedObject.Document.Cap.Visibility
    assert abs(full.Chassis.ViewObject.ShapeAppearance[0].Transparency-.72)<.01
    print('DISPLAY PASS',verify,flush=True)


if __name__=='__main__':
    main()
    # Avoid Qt teardown crashes on macOS only after all checks and saves succeeded.
    import os, sys
    if os.getenv("QT_QPA_PLATFORM") == "offscreen":
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
