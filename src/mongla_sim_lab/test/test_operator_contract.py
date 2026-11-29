"""Check active simulator docs against the installed ROS interface, without launching it."""

import re
import runpy
import subprocess
import unittest
from functools import lru_cache
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[3]
COMMAND = re.compile(r'\bros2 (run|launch) (mongla_(?:sim\w*|description\w*)) ([\w.-]+)([^`\n]*)')
LINK = re.compile(r'\]\(([^\s)]+)\)')


@lru_cache(maxsize=None)
def ros2(*args):
    return subprocess.check_output(('ros2', *args), text=True, timeout=15)


def command_problems(text, executables, launch_arguments):
    for verb, package, entry, tail in COMMAND.findall(text.replace('\\\n', ' ')):
        if verb == 'run':
            if entry not in executables(package):
                yield f'{package} {entry}: executable not installed'
            continue
        # Only check literal launch-argument keys, not shell variable values.
        supplied = set(re.findall(r'(?:^|\s)(\w+):=', tail))
        for name in sorted(supplied - launch_arguments(package, entry)):
            yield f'{package} {entry}: unknown launch argument {name}'


def link_problems(doc, text):
    # These docs use ordinary inline links and literal GitHub heading anchors.
    # Fenced examples do not become part of the documentation link graph.
    prose = re.sub(r'^```[^\n]*\n.*?^```[^\n]*', '', text, flags=re.M | re.S)
    for href in LINK.findall(prose):
        url = urlsplit(href)
        if url.scheme or url.netloc:
            continue
        target = (doc.parent / unquote(url.path)).resolve() if url.path else doc
        if not target.exists():
            yield f'{href}: missing target'
        elif url.fragment and target.suffix == '.md':
            headings = re.findall(r'^#{1,6}\s+(.+)$', target.read_text(), flags=re.M)
            slugs = {re.sub(r'[^\w -]', '', heading.lower()).replace(' ', '-') for heading in headings}
            if unquote(url.fragment) not in slugs:
                yield f'{href}: missing heading'


class OperatorContract(unittest.TestCase):
    def test_links_in_active_docs(self):
        docs = [ROOT / 'README.md', *sorted((ROOT / 'docs').rglob('*.md'))]
        problems = [f'{doc.relative_to(ROOT)}: {problem}' for doc in docs
                    for problem in link_problems(doc, doc.read_text())]
        self.assertFalse(problems, '\n'.join(problems))

    def test_documented_sim_commands_resolve_in_the_install(self):
        @lru_cache(maxsize=None)
        def executables(package):
            return {pair[1] for line in ros2('pkg', 'executables', package).splitlines()
                    if len(pair := line.split()) == 2 and pair[0] == package}

        @lru_cache(maxsize=None)
        def launch_arguments(package, entry):
            output = ros2('launch', package, entry, '--show-args')
            return set(re.findall(r"^\s+'(\w+)':$", output, flags=re.M))

        docs = [ROOT / 'README.md', ROOT / 'docs/operator-lab.md',
                ROOT / 'docs/designs/competition-worlds.md']
        problems = [f'{doc.relative_to(ROOT)}: {problem}' for doc in docs for problem in
                    command_problems(doc.read_text(), executables, launch_arguments)]
        self.assertFalse(problems, '\n'.join(problems))
        self.assertTrue(executables.cache_info().misses and launch_arguments.cache_info().misses,
                        'no documented simulator commands found')

    def test_documented_flow_bars_match_the_executed_scorer(self):
        doc = (ROOT / 'docs/operator-lab.md').read_text()
        section = doc.split('### Axial flow acceptance bars\n', 1)[1].split('\n##', 1)[0]
        bars = dict(re.findall(r'^\| `([A-Z_]+)` \| ([\d.]+) \|', section, flags=re.M))
        scorer = runpy.run_path(str(Path(__file__).with_name('score_live_flow.py')))
        self.assertEqual({name: float(value) for name, value in bars.items()}, {
            name: scorer[name] for name in ('MIN_SAMPLES', 'MIN_COVERAGE', 'MAX_MEDIAN_ERROR_M_S')
        })

    def test_checks_reject_broken_examples(self):
        text = 'ros2 run mongla_sim_lab absent\nros2 launch mongla_sim_lab perception.launch.py \\\n  typo:=1'
        self.assertEqual(list(command_problems(text, lambda _: {'lab'}, lambda *_: {'run'})), [
            'mongla_sim_lab absent: executable not installed',
            'mongla_sim_lab perception.launch.py: unknown launch argument typo',
        ])
        self.assertEqual(list(link_problems(ROOT / 'README.md', '[gone](#no-such-section)')),
                         ['#no-such-section: missing heading'])


if __name__ == '__main__':
    unittest.main()
