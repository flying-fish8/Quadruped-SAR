"""Small, string/comment aware reader for top-level Webots nodes."""
import re

TOKENS = re.compile(r'"(?:\\.|[^"\\])*"|#[^\n]*|[{}]')


def nodes(text):
    depth = 0
    for token in TOKENS.finditer(text):
        if token.group() == "{":
            if depth == 0:
                line_start = text.rfind("\n", 0, token.start()) + 1
                start = line_start
                kind = text[start:token.start()].strip().split()[-1]
            depth += 1
        elif token.group() == "}":
            depth -= 1
            if depth < 0:
                raise ValueError("Unbalanced Webots braces")
            if depth == 0:
                yield kind, start, token.end(), text[start:token.end()]
    if depth:
        raise ValueError("Unbalanced Webots braces")


def local_urls(text):
    return re.sub(r'https://raw.githubusercontent.com/cyberbotics/webots/[^/]+/',
                  'webots://', text)
