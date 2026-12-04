from pathlib import Path
import xml.etree.ElementTree as ET
import sys
p=Path(sys.argv[1])
t=ET.parse(p)
removed=[]
for parent in t.iter():
    for sensor in list(parent.findall("sensor")):
        if sensor.get("type") != "rgbd_camera":
            removed.append([sensor.get("name"),sensor.get("type")])
            parent.remove(sensor)
assert len(t.findall(".//sensor"))==1 and len(removed)>=13
assert t.find(".//plugin[@name='gz::sim::systems::Sensors']") is not None
camera=t.find(".//sensor[@type='rgbd_camera']/camera")
assert camera is not None
image=camera.find("image")
assert image.findtext("width")=="320" and image.findtext("height")=="240"
image.find("width").text="640"
image.find("height").text="480"
t.write(p,encoding="utf-8",xml_declaration=True)
print("Configured native 640x480 sensor; removed unrelated sensor tags:", removed, flush=True)
