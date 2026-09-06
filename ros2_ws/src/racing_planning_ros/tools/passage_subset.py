import json, struct, tarfile
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

class Subset:
    def __init__(self, path):
        self.tar=tarfile.open(path,'r:')
        self.manifest=json.load(self.tar.extractfile('manifest.json'))
        self.topics={t['name']:t for t in self.manifest['topics']}
        self.t0=self.manifest['t0']
    def raw(self,name):
        f=self.tar.extractfile(self.topics[name]['file'])
        while True:
            header=f.read(12)
            if not header:break
            assert len(header)==12
            ns,size=struct.unpack('<qI',header)
            data=f.read(size)
            assert len(data)==size
            yield ns,data
    def records(self,name):
        cls=get_message(self.topics[name]['type'])
        for ns,data in self.raw(name):yield ns,deserialize_message(data,cls)

def header_ns(message):
    return message.header.stamp.sec*10**9+message.header.stamp.nanosec

def parameter_value(value):
    field={1:'bool_value',2:'integer_value',3:'double_value',4:'string_value',
           5:'byte_array_value',6:'bool_array_value',7:'integer_array_value',
           8:'double_array_value',9:'string_array_value'}[value.type]
    result=getattr(value,field)
    return list(result) if value.type>=5 else result
