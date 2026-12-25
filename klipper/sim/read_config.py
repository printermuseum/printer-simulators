"""What Klipper itself makes of a config folder: python -I read_config.py KLIPPYDIR CONFIGDIR -> one JSON line
  files     every file that is read, in that order, relative to CONFIGDIR
  sections  {section: {option: value}} as klippy will see them
  empty     [include] patterns that match no file (Klipper says nothing about those)
  outside   [include] lines that lead out of CONFIGDIR: they are not followed
  error     what Klipper refuses, or null
Klipper's own parser does the reading, so this cannot disagree with klippy."""
import glob, json, os, sys
sys.path.insert(0, sys.argv[1])
import configfile       # noqa: E402

root = os.path.realpath(sys.argv[2]); main = os.path.join(root, 'printer.cfg')
res = {'files': ['printer.cfg'], 'sections': {}, 'empty': [], 'outside': [], 'error': None}


def inside(p):
    return os.path.commonpath([root, os.path.realpath(p)]) == root


class Reader(configfile.ConfigFileReader):
    def _resolve_include(self, source, spec, fileconfig, visited):
        pattern = os.path.join(os.path.dirname(source), spec.strip()); hits = glob.glob(pattern)
        where = '%s: [include %s]' % (os.path.relpath(source, root), spec.strip())
        if not all(map(inside, hits or [pattern])):
            res['outside'].append(where); return []
        if not hits and glob.has_magic(pattern):
            res['empty'].append(where)
        for h in sorted(hits):
            r = os.path.relpath(h, root)
            if r not in res['files']:
                res['files'].append(r)
        return super()._resolve_include(source, spec, fileconfig, visited)


class Save(configfile.ConfigAutoSave):
    def __init__(self):
        pass


try:
    r = Reader(); own, saved = Save()._find_autosave_data(r.read_config_file(main)); fc = r.build_fileconfig_with_includes(own, main)
    r.append_fileconfig(fc, Save()._strip_duplicates(saved, fc), '*AUTOSAVE*')
    res['sections'] = {s: dict(fc.items(s)) for s in fc.sections()}
except Exception as e:      # whatever it is, klippy meets the same and says it in its own words
    res['error'] = str(e).replace(root + os.sep, '')
print(json.dumps(res))
