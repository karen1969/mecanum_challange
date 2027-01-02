"""Load OpenNI enums after ctypes finishes initializing each type on Python 3.14."""
import sys

if sys.version_info >= (3, 14):
    from openni.utils import CEnumMeta

    class _EnumMeta(CEnumMeta):
        # ctypes initializes the concrete type in __init__, after __new__.
        __new__ = staticmethod(CEnumMeta.__bases__[0].__new__)

        def __init__(cls, name, bases, namespace):
            super().__init__(name, bases, namespace)
            namespace["_values_"].clear()
            for key in namespace["_names_"]:
                if not key.startswith("_"):
                    value = namespace[key]
                    setattr(cls, key, cls(value))
                    namespace["_names_"][key] = value
                    namespace["_values_"][value] = key

    from openni import utils

    class CEnum(utils.CEnum, metaclass=_EnumMeta):
        _names_ = {}
        _values_ = {}

    utils.CEnum = CEnum

from openni import openni2, _openni2 as c_api
