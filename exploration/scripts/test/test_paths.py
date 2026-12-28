#!/usr/bin/env python3
"""Every path that a file of this repository works out from its own place has to be there: joined from pieces (os.path.join, pathlib), "$here/../x" in
shell, ${CMAKE_CURRENT_SOURCE_DIR}/.. in CMake, $(find package)/x in launch files, /opt/skid-slam/x in the Dockerfile. A folder that moves leaves such a path
behind where a search for the whole path finds nothing. No ROS, nothing is started.   python3 exploration/scripts/test/test_paths.py [--list] [repository]"""
import ast
import glob
import os
import re
import subprocess
import sys

ARGS = [a for a in sys.argv[1:] if a != '--list']
REPO = os.path.realpath(ARGS[0] if ARGS else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
OURS = ('exploration/', 'core/', 'ros1/', 'ros2/', 'docker/', 'scripts/', 'viewer/')
# not in a clone: submodules (and what is patched into them), what setup, a build or a run writes; and names that code tests for because they may be absent
MADE = re.compile(r'thirdparty/|/generated\b|/patches/tbai|/build\b|/devel\b|/artifacts|__pycache__|\.gbplanner_anymal_c|\.exploration_context|/pydeps|/libh1_stand\.so|/(marslab|mare)/runs\b|/humanoid/policies\b|/marslab_\*\.pth')
# tests that are started by hand, or skipped, and name files of the source stack that never were in this repository
OLD = tuple('exploration/ros1/' + f for f in (
    'aerial/skid_aerial_control/scripts/test_aerial_attitude_gazebo.py', 'aerial/skid_aerial_control/scripts/test_tare_aerial_flight.py', 'skid_exploration/test/anymal_crossing.launch',
    'skid_exploration/test/test_gbplanner_aerial_bridge_verification.py', 'skid_exploration/test/test_gt_odometry_ros.py'))
ABSENT = re.compile(r'/scripts/stop\.sh$|/config/gbplanner/\*/tare|/docs/a\.md|/ros1/b\.sh|/test_c\.sh')   # MarsLab's own scripts/stop.sh, called after a cd; a planner that load_scene_profile.py refuses; three files that test_docker_run.sh makes up
WORD = re.compile(r'(?<![\w./$}*-])((?:exploration|core|envs|configs|patches|ros1|scripts)/[\w./-]*\w)(?![\w*${%<\[]|/[*${%<])')


def words(line):
    """names of our folders written out whole: from the repository, from exploration/ (where the run scripts stand) or from the file's own place"""
    return [w for w in WORD.findall(line) if '.' in w.split('/')[-1] or w.count('/') > 1]


class Python:
    """The strings an expression can be, '*' for a part that is not known. Names are taken by name over the whole file, a function by what it returns."""

    def __init__(self, path):
        self.path, self.tree = path, ast.parse(open(path, errors='replace').read())
        self.names, self.returns, self.busy = {}, {}, set()
        for n in ast.walk(self.tree):
            if isinstance(n, ast.Assign):
                for t in n.targets:
                    if isinstance(t, ast.Name):
                        self.names.setdefault(t.id, []).append(n.value)
                    elif isinstance(t, ast.Tuple) and isinstance(n.value, ast.Tuple) and len(t.elts) == len(n.value.elts):
                        for a, b in zip(t.elts, n.value.elts):
                            if isinstance(a, ast.Name):
                                self.names.setdefault(a.id, []).append(b)
            elif isinstance(n, ast.FunctionDef):
                self.returns[n.name] = [r.value for r in ast.walk(n) if isinstance(r, ast.Return) and r.value is not None]

    def every(self, nodes):
        out = [v for n in nodes for v in self.value(n)]
        return sorted(set(out))[:20] or ['*']

    def value(self, n):
        if isinstance(n, ast.Constant):
            return [n.value if isinstance(n.value, str) else str(n.value)]
        if isinstance(n, ast.Name):
            if n.id == '__file__':
                return [self.path]
            if n.id in self.busy or n.id not in self.names:
                return ['*']
            self.busy.add(n.id)
            out = self.every(self.names[n.id])
            self.busy.discard(n.id)
            return out
        if isinstance(n, ast.BoolOp):
            return self.every(n.values)
        if isinstance(n, ast.IfExp):
            return self.every([n.body, n.orelse])
        if isinstance(n, ast.BinOp):
            if isinstance(n.op, ast.Mod):
                return [re.sub(r'%[-0-9.]*[a-z]', '*', v) for v in self.value(n.left)]
            sep = {ast.Add: '', ast.Div: '/'}.get(type(n.op))
            return ['*'] if sep is None else [a + sep + b for a in self.value(n.left) for b in self.value(n.right)][:20]
        if isinstance(n, ast.JoinedStr):
            return [''.join(v.value if isinstance(v, ast.Constant) else '*' for v in n.values)]
        if isinstance(n, ast.Attribute) and n.attr == 'parent':
            return [os.path.dirname(v) for v in self.value(n.value)]
        if isinstance(n, ast.Subscript) and isinstance(n.value, ast.Attribute) and n.value.attr == 'parents':
            i = getattr(n.slice, 'value', n.slice)
            i = getattr(i, 'value', i)
            return [self.up(v, i + 1) for v in self.value(n.value.value)] if isinstance(i, int) else ['*']
        if isinstance(n, ast.Call):
            f = n.func.attr if isinstance(n.func, ast.Attribute) else getattr(n.func, 'id', '')
            if f == 'join' and n.args and not isinstance(n.func.value, ast.Constant):
                out = ['']
                for a in n.args:
                    part = ['*'] if isinstance(a, ast.Starred) else self.value(a)
                    out = [os.path.join(x, y) for x in out for y in part][:20]
                return out
            if f == 'dirname':
                return [os.path.dirname(v) for v in self.value(n.args[0])]
            if f in ('abspath', 'realpath', 'normpath', 'Path', 'str', 'expanduser') and n.args:
                return self.value(n.args[0])
            if f in ('resolve', 'absolute') and isinstance(n.func, ast.Attribute):
                return self.value(n.func.value)
            if f in self.returns and f not in self.busy:
                self.busy.add(f)
                out = self.every(self.returns[f])
                self.busy.discard(f)
                return out
        return ['*']

    @staticmethod
    def up(v, n):
        for _ in range(n):
            v = os.path.dirname(v)
        return v

    def paths(self):
        for n in ast.walk(self.tree):
            if isinstance(n, ast.Constant) and isinstance(n.value, str) and re.match(r'(exploration|core)/', n.value) and '\n' not in n.value:
                for w in words(n.value):
                    yield n.lineno, w
            if isinstance(n, (ast.Call, ast.BinOp, ast.Attribute, ast.Subscript)):
                for v in self.value(n):
                    if v.startswith(REPO):
                        yield n.lineno, v


def shell(path):
    text = open(path, errors='replace').read()
    me = os.path.dirname(path)
    here = r'"?\$\(dirname "?(?:\$\{BASH_SOURCE\[0\]\}|\$0|\$\(readlink -f "?(?:\$0|\$\{BASH_SOURCE\[0\]\})"?\))"?\)"?'
    names = {}

    def put(s, but=''):   # a value may use the name it is given to: x=$folder/$x.json
        s = re.sub(r'\$\{\w+[^\w}][^}]*\}|\$%s\b' % (but or '-'), '*', s)
        for _ in range(4):
            s = re.sub(r'\$\{(\w+)\}|\$(\w+)', lambda m: names.get(m.group(1) or m.group(2), m.group(0)), s)
        return s
    end = None   # the lines of a here-document are another program's
    for n, line in enumerate(text.split('\n'), 1):
        if end:
            end = None if line.strip() == end else end
            continue
        if line.lstrip().startswith('#'):
            continue
        end = (re.findall(r"<<-?\s*['\"]?([A-Z]\w*)['\"]?", line) or [None])[0]
        line = re.sub(here, me, line)
        for m in re.finditer(r'(?:^|[\s;(])(?:local )?(\w+)=(?:"?\$\(cd "?([^"&;]*?)"?(?:/([^"&;]*?))?"? && pwd\)"?|"?\$\(dirname "?([^")]*)"?\)"?|"?([^\s;"]+)"?)', line):
            folder, below, whose, word = m.group(2, 3, 4, 5)
            own = m.group(1)
            v = os.path.dirname(put(whose, own)) if whose else put(word or (folder or '') + ('/' + below if below else ''), own)
            if v.startswith(REPO) and '$(' not in v:
                names[m.group(1)] = os.path.normpath(v)
        for w in words(line):
            yield n, w
        for w in re.findall(r"""[^\s"'<>;|()`=,]*(?:\$\{?\w+\}?|%s)/[^\s"'<>;|()`,]*""" % re.escape(REPO), line):
            v = re.sub(r'\$\{?\w+[^/]*\}?|\{\w+(,\w+)+\}', '*', put(w)).split(':')[0].rstrip('.\\')
            v = re.sub(r'\$$', '*', v)
            if v.startswith(REPO) and REPO not in v[1:]:   # twice: a name or a whole path is allowed there, and here it is the path
                yield n, v


def cmake(path):
    names, text = {k: os.path.dirname(path) for k in ('CMAKE_CURRENT_SOURCE_DIR', 'CMAKE_CURRENT_LIST_DIR', 'CMAKE_SOURCE_DIR')}, open(path).read()
    text = re.sub(r'(?m)^\s*#.*', '', text)

    def put(s):
        for _ in range(4):
            s = re.sub(r'\$\{(\w+)\}', lambda m: names.get(m.group(1), m.group(0)), s)
        return s
    for m in re.finditer(r'(set|get_filename_component)\(\s*(\w+)\s+"?([^\s")]+)"?|"?([^\s"();]*\$\{\w+\}[^\s"();]*)"?', text):
        if m.group(1):
            v = put(m.group(3))
            if v.startswith(REPO):
                names[m.group(2)] = v
        else:
            v = put(m.group(4))
        v = v.split('=', 1)[-1]
        if v.startswith(REPO) and '..' in v or v.startswith(REPO) and m.group(1):
            yield text.count('\n', 0, m.start()) + 1, re.sub(r'\$\{\w+\}', '*', v)


def main():
    files = subprocess.run(['git', '-C', REPO, 'ls-files', '-co', '--exclude-standard'], stdout=subprocess.PIPE, universal_newlines=True).stdout.split('\n')
    files = [f for f in files if f.startswith(OURS) and os.path.isfile(os.path.join(REPO, f)) and 'thirdparty/' not in f and '/vendor/' not in f]
    packages = {}
    for f in files:
        if f.endswith('package.xml') and '/ros2/' not in f and not f.startswith('ros2/'):
            packages[re.search(r'<name>\s*(\S+?)\s*</name>', open(os.path.join(REPO, f)).read()).group(1)] = os.path.join(REPO, os.path.dirname(f))

    def launch(path):
        for n, line in enumerate(re.sub(r'(?s)<!--.*?-->', lambda m: '\n' * m.group(0).count('\n'), open(path).read()).split('\n'), 1):
            for p, rest in re.findall(r"\$\(find (\w+)\)((?:/[^\s\"':;$]*(?:\$\((?:arg|env|optenv) [^)]*\)[^\s\"':;$]*)*)?)", line):
                if p in packages:
                    yield n, packages[p] + re.sub(r'\$\([^)]*\)', '*', rest)

    def docker(path):
        for n, line in enumerate(open(path), 1):
            for w in re.findall(r'/opt/skid-slam(/[^\s"\';:&|)]+)|(?:python3|bash|cp -r) (exploration/[^\s;&]+)', '' if line.startswith('#') else line):
                yield n, REPO + '/' + re.sub(r'\$\{\w+\}', '*', (w[0] or w[1]).strip('/'))
    seen, bad = set(), []
    for f in files:
        path = os.path.join(REPO, f)
        with open(path, 'rb') as b:
            head = b.read(80)
        if f.endswith('.py') or head.startswith(b'#!') and b'python' in head.split(b'\n')[0]:
            found = Python(path).paths()
        elif f.endswith('.sh') or head.startswith(b'#!') and b'sh' in head.split(b'\n')[0]:
            found = shell(path)
        elif f.endswith(('CMakeLists.txt', '.cmake')):
            found = cmake(path)
        elif f.endswith(('.launch', '.test', '.xacro')) and '/ros2/' not in f:
            found = launch(path)
        elif 'Dockerfile' in f:
            found = docker(path)
        else:
            continue
        for n, v in found:
            if not os.path.isabs(v):
                near = [os.path.join(d, v) for d in (REPO, os.path.join(REPO, 'exploration'), os.path.dirname(path), os.path.dirname(os.path.dirname(path)))]
                v = next((x for x in near if os.path.exists(x)), near[0])
            v = os.path.normpath(v)
            if not v.startswith(REPO + '/') or (f, v) in seen:
                continue
            seen.add((f, v))
            there = bool(glob.glob(v) if '*' in v else os.path.exists(v))
            skip = 'made later' if MADE.search(v) else 'source stack' if f in OLD or ABSENT.search(v) else ''
            if '--list' in sys.argv:
                print('%s | %s:%d | %s' % ('ok' if there else skip or 'MISSING', f, n, os.path.relpath(v, REPO)))
            if not there and not skip:
                bad.append('%s:%d  %s' % (f, n, os.path.relpath(v, REPO)))
    for b in bad:
        print('FAIL: ' + b)
    if not bad:
        print('ok: %d computed paths in %d files are there' % (len(seen), len({f for f, _ in seen})))
    return bool(bad)


if __name__ == '__main__':
    sys.exit(main())
