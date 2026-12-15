import xml.etree.ElementTree as ET

from mocube_sim.plotjuggler_live import with_streamer

LAYOUT = """<?xml version='1.0' encoding='UTF-8'?>
<root>
 <tabbed_widget name="Main Window" parent="main_window">
  <Tab tab_name="s_cur"><plot><curve name="/modules/modules[0]/servo_currents[0]"/></plot></Tab>
 </tabbed_widget>
</root>
"""


def test_with_streamer_adds_element():
    root = ET.fromstring(with_streamer(LAYOUT))
    streamers = root.findall('previouslyLoaded_Streamer')
    assert [s.get('name') for s in streamers] == ['ROS2 Topic Subscriber']
    # 元の中身は残す
    assert root.find('.//curve').get('name') == '/modules/modules[0]/servo_currents[0]'


def test_with_streamer_replaces_existing():
    once = with_streamer(LAYOUT, 'Other')
    root = ET.fromstring(with_streamer(once))
    assert [s.get('name') for s in root.findall('previouslyLoaded_Streamer')] == [
        'ROS2 Topic Subscriber']
