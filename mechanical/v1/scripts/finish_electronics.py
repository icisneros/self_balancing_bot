"""FreeCAD GUI Python. Set visible parts, link-only translucency and camera."""
def main():
    import FreeCAD as App
    import FreeCADGui as Gui
    from pathlib import Path
    import sys
    root = Path(__file__).resolve().parents[1] / 'assembly'
    verify = '--verify' in sys.argv
    Gui.showMainWindow()
    full = App.openDocument(str(root/'V1_Full.FCStd'))
    full.recompute()
    frame = full.Chassis.LinkedObject.Document
    pkg = full.Electronics.LinkedObject.Document
    for d in (frame,pkg,full):
        for o in d.Objects:
            if o.TypeId in ('App::Part','App::Link') or hasattr(o,'Finish'):
                if not verify:
                    o.Visibility = True
                assert o.Visibility and o.ViewObject.Visibility, o.Name
            if hasattr(o,'Finish'):
                rgb = tuple(x/255. for x in bytes.fromhex(o.Finish))
                if not verify:
                    o.ViewObject.ShapeColor = rgb
                assert all(abs(a-b)<.01 for a,b in zip(o.ViewObject.ShapeColor,rgb)),o.Name
        if d == full and not verify:
            v = full.Chassis.ViewObject
            v.OverrideMaterial = True
            material = v.ShapeAppearance[0]
            material.Transparency = .72
            v.ShapeAppearance = [material]
        if d == full and not verify:
            eye = App.Vector(1,-.36,.22) if d==full else App.Vector(1,-.23,.28)
            cam = Gui.getDocument(d.Name).activeView()
            if cam:
                cam.setCameraOrientation(App.Rotation(App.Vector(),App.Vector(0,0,1),eye,'ZYX'))
                cam.fitAll()
        d.recompute()
        if not verify:
            d.save()
        print('VIEW',d.Name,'visible',flush=True)
    print('VIEW',pkg.RedPCB.ViewObject.ShapeColor,full.Chassis.ViewObject.Transparency,flush=True)
    v = full.Chassis.ViewObject
    print('VIEW material',v.ShapeAppearance[0].Transparency, v.OverrideMaterial,flush=True)
    assert v.OverrideMaterial and abs(v.ShapeAppearance[0].Transparency-.72)<.01
    print('VIEW PASS',flush=True)


if __name__ == '__main__':
    main()
    # Avoid Qt teardown crashes on macOS only after all checks and saves succeeded.
    import os, sys
    if os.getenv("QT_QPA_PLATFORM") == "offscreen":
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
