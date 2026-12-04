from collections import Counter
from html.parser import HTMLParser
from pathlib import Path
import unittest


class NavigationControlsTests(unittest.TestCase):
    def test_end_button_is_unique_and_outside_localization_gate(self):
        class Parser(HTMLParser):
            def __init__(self):
                super().__init__()
                self.stack, self.ancestors, self.ids = [], None, Counter()
            def handle_starttag(self, tag, attrs):
                ident = dict(attrs).get('id')
                if ident:
                    self.ids[ident] += 1
                    if ident == 'end-navigation':
                        self.ancestors = list(self.stack)
                if tag not in {'area', 'base', 'br', 'col', 'embed', 'hr', 'img', 'input', 'link', 'meta', 'param', 'source', 'track', 'wbr'}:
                    self.stack.append((tag, ident))
            def handle_endtag(self, tag):
                for index in range(len(self.stack)-1, -1, -1):
                    if self.stack[index][0] == tag:
                        del self.stack[index:]
                        break
        parser = Parser()
        parser.feed((Path(__file__).resolve().parents[2] / 'web/workbench-next/index.html').read_text())
        self.assertIsNotNone(parser.ancestors)
        self.assertFalse(any(ident == 'nav-gated' for tag, ident in parser.ancestors))
        self.assertEqual({ident: count for ident, count in parser.ids.items() if count > 1}, {})
