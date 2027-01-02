"""Persist link view providers. Headless-only App::Link saves can open hidden."""


def main():
    import FreeCAD as App
    import FreeCADGui as Gui
    from pathlib import Path
    from tempfile import TemporaryDirectory
    Gui.showMainWindow()
    for name in ('assembly', 'printed_parts'):
        path = Path('../baseline', name + '.FCStd').resolve()
        doc = App.openDocument(str(path))
        for obj in doc.Objects:
            if obj.TypeId == 'App::Link':
                obj.ViewObject.hide()
                obj.ViewObject.show()
        doc.recompute()
        view = Gui.activeDocument().activeView()
        view.viewAxonometric()
        view.fitAll()
        with TemporaryDirectory(dir=path.parent.parent) as stage:
            saved = Path(stage) / path.name
            doc.saveAs(str(saved))
            App.closeDocument(doc.Name)
            saved.replace(path)
        doc = App.openDocument(str(path))
        links = [obj for obj in doc.Objects if obj.TypeId == 'App::Link']
        assert len(links) == 11 and all(obj.ViewObject.Visibility for obj in links), name
        App.closeDocument(doc.Name)
        print('Visible links verified', name, flush=True)


if __name__ == '__main__':
    main()
    # Avoid Qt teardown crashes on macOS after both documents have closed.
    import os
    if os.getenv('QT_QPA_PLATFORM') == 'offscreen':
        os._exit(0)
