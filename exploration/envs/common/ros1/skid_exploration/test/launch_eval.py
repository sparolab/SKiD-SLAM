"""What a launch file says for given arguments and environment, without ROS: one flat list of its elements with if /
unless, $(arg), $(env), $(optenv), $(find) and $(eval) resolved as roslaunch does. Includes are listed, not followed.
Enough for the launch files tested here; roslaunch itself is the reference (roslaunch --dump-params, --nodes)."""
import re
import xml.etree.ElementTree as ET


class Missing(Exception):
    """$(env NAME) without NAME: roslaunch stops there"""


def convert(text):
    for kind in (int, float):
        try:
            return kind(text)
        except ValueError:
            pass
    return {'true': True, 'false': False}.get(text.lower(), text)


class Evaluator:
    def __init__(self, args, env):
        self.given, self.args, self.environ = dict(args), {}, env

    def env(self, name):
        if name not in self.environ:
            raise Missing(name)
        return self.environ[name]

    def optenv(self, name, default=''):
        return self.environ.get(name, default)

    @staticmethod
    def find(package):
        return '/' + package

    def value(self, text):
        text = text.strip() if text.startswith('$(eval') else text
        if text.startswith('$(eval ') and text.endswith(')'):
            scope = {'arg': lambda n: convert(self.args[n]), 'env': self.env, 'optenv': self.optenv, 'find': self.find,
                     '__builtins__': {}, 'int': int, 'float': float, 'str': str, 'min': min, 'max': max, 'dict': dict,
                     'True': True, 'False': False, 'true': True, 'false': False}
            scope.update({k: convert(v) for k, v in self.args.items() if k not in scope})
            return str(eval(text[7:-1], scope))

        def one(match):
            words = match.group(1).split()
            if words[0] == 'arg':
                return self.args[words[1]]
            if words[0] == 'env':
                return str(self.env(words[1]))
            if words[0] == 'optenv':
                return str(self.environ.get(words[1], ' '.join(words[2:])))
            if words[0] == 'find':
                return self.find(words[1])
            raise ValueError(match.group(0))
        return re.sub(r'\$\(([^()]*)\)', one, text)

    def true(self, text):
        v = convert(self.value(text))
        assert v in (True, False, 0, 1), text
        return bool(v)

    def walk(self, element, path, out, inside_include=False):
        for child in element:
            if not isinstance(child.tag, str):
                continue
            a = child.attrib
            if ('if' in a and not self.true(a['if'])) or ('unless' in a and self.true(a['unless'])):
                continue
            if child.tag == 'arg' and not inside_include:
                if 'value' in a:
                    self.args[a['name']] = self.value(a['value'])
                elif a['name'] in self.given:
                    self.args[a['name']] = str(self.given[a['name']])
                elif 'default' in a:
                    self.args[a['name']] = self.value(a['default'])
                continue
            shown = {k: self.value(v) for k, v in sorted(a.items()) if k not in ('if', 'unless')}
            text = (child.text or '').strip()
            if text:
                shown['text'] = self.value(text) if a.get('subst_value') == 'true' else text
            here = '%s/%s%s' % (path, child.tag, '[%s]' % shown['name'] if 'name' in shown else '')
            out.append((here, shown))
            self.walk(child, here, out, child.tag == 'include')
        return out


def elements(path_or_text, args=None, env=None):
    root = ET.fromstring(path_or_text) if path_or_text.lstrip().startswith('<') else ET.parse(path_or_text).getroot()
    return Evaluator(args or {}, env or {}).walk(root, '', [])
