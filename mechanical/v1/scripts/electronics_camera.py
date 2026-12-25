"""Frame the two assemblies consistently, including the linked package with no active view."""
from carrier import App, FULL, PACKAGE
from battery import V
from xml.etree import ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED


def camera(path, target, height, direction=None):
    with ZipFile(path) as z:
        data = {key:z.read(key) for key in z.namelist()}
    gui = ET.fromstring(data['GuiDocument.xml'])
    eye = direction or V(1,-.34,.25)
    rotation = App.Rotation(V(),V(0,0,1),eye,'ZYX')
    def xyz(v):
        return ' '.join(str(x) for x in v)
    gui.find('Camera').set('settings',f"""OrthographicCamera {{
 viewportMapping ADJUST_CAMERA
 position {xyz(target+eye.normalize()*400)}
 orientation {xyz(rotation.Axis)} {rotation.Angle}
 nearDistance 1
 farDistance 900
 aspectRatio 1
 focalDistance 400
 height {height}
}}""")
    data['GuiDocument.xml']=ET.tostring(gui,encoding='utf-8',xml_declaration=True)
    tmp = path.with_suffix('.stage')
    with ZipFile(tmp,'w',ZIP_DEFLATED) as z:
        z.comment = b'FreeCAD Document'
        for name, contents in data.items():
            z.writestr(name,contents)
    tmp.replace(path)


if __name__ == '__main__':
    camera(PACKAGE,V(10,52.5,-39),120)
    camera(FULL,V(0,0,76),266)
