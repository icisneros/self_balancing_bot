"""Save and read back appearance in the FreeCAD GUI, including all new parts."""
def main():
    import FreeCAD as App
    import FreeCADGui as Gui
    import sys
    from pathlib import Path
    Gui.showMainWindow()
    verify = '--verify' in sys.argv
    root = Path(__file__).resolve().parents[1]
    full = App.openDocument(str(root / 'assembly/V1_Full.FCStd'))
    for d in [full.Electronics.LinkedObject.Document,full.BatteryHarness.LinkedObject.Document,full]:
        for o in d.Objects:
            if o.TypeId in ('App::Part','App::Link') or hasattr(o,'Finish'):
                if not verify:
                    o.Visibility = True
                assert o.Visibility and o.ViewObject.Visibility
            if hasattr(o,'Finish'):
                color = tuple(i/255. for i in bytes.fromhex(o.Finish))
                if not verify:
                    o.ViewObject.ShapeColor = color
                assert all(abs(x-y)<.01 for x,y in zip(o.ViewObject.ShapeColor,color)),o.Name
        d.recompute()
        if not verify:
            d.save()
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
