# Builds the proxy classes of one API namespace from the host's class table.
#
# Every class becomes an ordinary Python class whose members forward to the native module:
# properties read and write through `_get`/`_set`, methods through `_call`, static methods
# through `_static`. The generated source gives each member its real signature and
# annotations, so argument-count errors, defaults and `__annotations__` look the way programs
# expect.

import sys
import weakref

_CLASSES = {}
_VECTORS = {}


def _python_name(class_type):
    namespace, name = class_type.split('::')[1:3]
    return 'cw.' + namespace + '.' + name


def _wrap(handle):
    if handle is None:
        return None
    cls = _CLASSES.get(handle.object_type)
    if cls is None:
        cls = _CLASSES['cw::core::Base']
    proxy = object.__new__(cls)
    object.__setattr__(proxy, 'this', handle)
    return proxy


def _vector(element, items):
    cls = _VECTORS.get(element)
    if cls is None:
        cls = _make_vector(element)
        _VECTORS[element] = cls
    vector = object.__new__(cls)
    object.__setattr__(vector, '_items', list(items))
    return vector


def _make_vector(element):
    def __len__(self):
        return len(self._items)

    def __getitem__(self, i):
        return self._items[i]

    def __iter__(self):
        return iter(list(self._items))

    def __bool__(self):
        return len(self._items) != 0

    def size(self):
        return len(self._items)

    def empty(self):
        return len(self._items) == 0

    def __repr__(self):
        return '<cw.core.%sVector>' % element

    namespace = {
        '__len__': __len__,
        '__getitem__': __getitem__,
        '__iter__': __iter__,
        '__bool__': __bool__,
        '__nonzero__': __bool__,
        'size': size,
        'empty': empty,
        '__repr__': __repr__,
        '__module__': 'cw.core',
    }
    return type(element + 'Vector', (object,), namespace)


def _signature(params):
    parts = []
    for name, annotation, has_default, default in params:
        text = '%s: "%s"' % (name, annotation)
        if has_default:
            text += '=' + repr(default)
        parts.append(text)
    return parts


def _call_args(params):
    names = [name for name, _, _, _ in params]
    if not names:
        return '()'
    return '(' + ', '.join(names) + ',)'


def _class_source(desc, module):
    name = desc['name']
    class_type = desc['class_type']
    lines = []
    kind = desc['kind']
    if kind == 'enum':
        lines.append('class %s(object):' % name)
        for value_name, value in desc['values']:
            lines.append('    %s = %d' % (value_name, value))
        lines.append('    def __init__(self):')
        lines.append('        pass')
        lines.append('    @staticmethod')
        lines.append('    def classType() -> "str":')
        lines.append('        return %r' % class_type)
        return '\n'.join(lines) + '\n'
    if kind == 'handler':
        args = desc['args']
        lines.append('class %s(object):' % name)
        lines.append('    def notify(self, eventArgs: "%s") -> "void":' % args.split('::')[-1])
        lines.append('        return _core._handler_notify(self, eventArgs)')
        lines.append('    def __init__(self):')
        lines.append('        if self.__class__ == %s:' % name)
        lines.append('            _self = None')
        lines.append('        else:')
        lines.append('            _self = self')
        lines.append('        self.this = _core._new_director(_self, %r)' % class_type)
        lines.append('    def __disown__(self):')
        lines.append('        _core._disown(self)')
        lines.append('        return weakref.proxy(self)')
        lines.append('%s.cast = lambda arg: arg if isinstance(arg, %s) else None' % (name, name))
        return '\n'.join(lines) + '\n'
    base = desc['base']
    base_name = '_cw_classes[%r]' % base if base else 'object'
    lines.append('class %s(%s):' % (name, base_name))
    lines.append('    def __init__(self, *args, **kwargs):')
    lines.append('        raise AttributeError("No constructor defined")')
    lines.append('    def __eq__(self, rhs: "%s") -> "bool":' % name)
    lines.append('        if not isinstance(self, type(rhs)):')
    lines.append('            return False')
    lines.append('        return _core._eq(self, rhs)')
    lines.append('    def __ne__(self, rhs: "%s") -> "bool":' % name)
    lines.append('        if not isinstance(self, type(rhs)):')
    lines.append('            return True')
    lines.append('        return _core._ne(self, rhs)')
    lines.append('    __hash__ = None')
    lines.append('    def __repr__(self):')
    lines.append('        return "<class %r>"' % _python_name(class_type))
    if desc['collection']:
        lines.append('    def __len__(self) -> "int":')
        lines.append('        return _core._get(self, "count")')
        lines.append('    def __getitem__(self, i: "int") -> "%s":' % desc['item_type'])
        lines.append('        if i < 0:')
        lines.append('            i = len(self) + i')
        lines.append('        if i < 0 or i >= len(self):')
        lines.append('            raise IndexError("The index (%d) is out of range." % i)')
        lines.append('        return _core._call(self, "item", (i,))')
        lines.append('    def __iter__(self):')
        lines.append('        i = 0')
        lines.append('        while i < len(self):')
        lines.append('            yield self.item(i)')
        lines.append('            i = i + 1')
    lines.append('    @staticmethod')
    lines.append('    def classType() -> "str":')
    lines.append('        return %r' % class_type)
    properties = []
    for member in desc['members']:
        mname = member['name']
        mkind = member['kind']
        if mkind == 'property':
            lines.append('    def _get_%s(self) -> "%s":' % (mname, member['returns']))
            lines.append('        return _core._get(self, %r)' % mname)
            if member['settable']:
                lines.append('    def _set_%s(self, value: "%s") -> "bool":' % (mname, member['set_type']))
                lines.append('        return _core._set(self, %r, value)' % mname)
            properties.append((mname, member['settable']))
        elif mkind == 'method':
            params = member['params']
            signature = ', '.join(['self'] + _signature(params))
            lines.append('    def %s(%s) -> "%s":' % (mname, signature, member['returns']))
            lines.append('        return _core._call(self, %r, %s)' % (mname, _call_args(params)))
        else:
            params = member['params']
            signature = ', '.join(_signature(params))
            lines.append('    @staticmethod')
            lines.append('    def %s(%s) -> "%s":' % (mname, signature, member['returns']))
            lines.append('        return _core._static(%r, %r, %s)' % (class_type, mname, _call_args(params)))
    for mname, settable in properties:
        if settable:
            lines.append('%s.%s = property(%s._get_%s, %s._set_%s)' % (name, mname, name, mname, name, mname))
        else:
            lines.append('%s.%s = property(%s._get_%s)' % (name, mname, name, mname))
    lines.append('%s.cast = lambda arg: arg if isinstance(arg, %s) else None' % (name, name))
    return '\n'.join(lines) + '\n'


def populate(namespace_dict, namespace, core):
    """Defines every class of `namespace` in the module dictionary `namespace_dict`."""
    namespace_dict['_core'] = core
    namespace_dict['weakref'] = weakref
    module = namespace_dict['__name__']
    namespace_dict['_cw_classes'] = _CLASSES
    for desc in core._schema(namespace):
        source = _class_source(desc, module)
        code = compile(source, '<%s proxy %s>' % (module, desc['name']), 'exec')
        exec(code, namespace_dict)
        cls = namespace_dict[desc['name']]
        cls.__module__ = module
        _CLASSES[desc['class_type']] = cls
