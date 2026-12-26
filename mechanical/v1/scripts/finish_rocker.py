"""Apply and read back the switch display without changing linked chassis files."""
def run():
    import FreeCAD as App
    import FreeCADGui as Gui
    from pathlib import Path
    import sys
    root = Path(__file__).resolve().parents[1]
    verify = '--verify' in sys.argv
    Gui.showMainWindow()
    full = App.openDocument(str(root/'assembly/V1_Full.FCStd'))
    full.recompute()
    switch = full.PowerSwitch.LinkedObject.Document
    for o in switch.RockerSwitch.Group:
        if not hasattr(o,'Finish'):
            continue
        rgb = tuple(v/255. for v in bytes.fromhex(o.Finish))
        if not verify:
            o.Visibility = True
            o.ViewObject.ShapeColor = rgb
        assert o.Visibility and o.ViewObject.Visibility
        assert all(abs(a-b)<.01 for a,b in zip(rgb,o.ViewObject.ShapeColor))
    if not verify:
        switch.save()
        full.PowerSwitch.Visibility = True
        full.recompute()
        full.save()
    for o in full.Objects:
        if o.TypeId=='App::Link':
            assert o.Visibility and o.ViewObject.Visibility and o.LinkedObject.Visibility
    assert full.Chassis.LinkedObject.Document.Cap.Visibility
    assert abs(full.Chassis.ViewObject.ShapeAppearance[0].Transparency-.72)<.01
    print('DISPLAY PASS',verify,flush=True)


if __name__=='__main__':
    run()
    # Avoid Qt teardown crashes on macOS only after all checks and saves succeeded.
    import os, sys
    if os.getenv("QT_QPA_PLATFORM") == "offscreen":
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
