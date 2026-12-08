import sys, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
while r.has_next():
    topic, data, t = r.read_next()
    if topic == "/rosout":
        m = deserialize_message(data, get_message(types[topic])); print("LOG", t/1e9, m.name, m.msg[:300])
    elif topic == "/parameter_events":
        m = deserialize_message(data, get_message(types[topic]))
        print("PARAM", t/1e9, m.node, [(p.name, p.value) for p in list(m.new_parameters)+list(m.changed_parameters)][:40])
