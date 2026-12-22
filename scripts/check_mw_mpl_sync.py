#!/usr/bin/env python3
"""Check that a Maple worksheet (.mw) and its exported .mpl hold the same code.

Both files are committed, so an edit has to be applied to both. This script
compares the code lines of the two and reports lines that exist only in one of
them. Call it with the worksheets to check, or without arguments for all .mw
files of the repository.

The .mw stores the code inside <EC-CodeEditor> elements and inside
<Text-field style="Maple Input"> elements, with XML entities, with non-ASCII
characters as octal escapes of their UTF-8 bytes, and with the backslash as
\\134.

Moritz Schappler, moritz.schappler@imes.uni-hannover.de, 2026-12
(C) Institut fuer Mechatronische Systeme, Leibniz Universitaet Hannover
"""
import html
import os
import re
import sys


def unescape_mw(text):
    """Turn the stored form of the worksheet back into plain Maple code."""
    text = re.sub(r'<[^>]+>', '', text)  # nested <Font>, <Hyperlink>, ...
    text = html.unescape(text)
    text = re.sub(r'\\(\d{3})',
                  lambda m: bytes([int(m.group(1), 8)]).decode('latin1'), text)
    try:
        text = text.encode('latin1').decode('utf-8')
    except (UnicodeDecodeError, UnicodeEncodeError):
        pass  # already plain ASCII
    return text


def code_lines_mw(path):
    with open(path, encoding='utf-8', errors='replace') as f:
        mw = f.read()
    out = []
    pattern = (r'<EC-CodeEditor\b[^>]*>(.*?)</EC-CodeEditor>'
               r'|<Text-field([^>]*style="Maple Input"[^>]*)>(.*?)</Text-field>')
    for m in re.finditer(pattern, mw, re.S):
        block = m.group(1) if m.group(1) is not None else m.group(3)
        out += unescape_mw(block).split('\n')
    return [l.rstrip() for l in out if l.strip()]


def code_lines_mpl(path):
    # a few of the older .mpl files are latin-1, not utf-8
    with open(path, encoding='utf-8', errors='replace') as f:
        lines = f.read().split('\n')
    # The export writes the text fields as comments; they carry no code, and
    # it adds a lone ';' for the groups whose result is displayed.
    return [l.rstrip() for l in lines
            if l.strip() not in ('', ';') and not l.lstrip().startswith('#')]


def normalise(line):
    """Drop what the two files legitimately store differently.

    Some of the older .mpl files are latin-1 while the .mw is utf-8, and the
    export breaks long lines with a backslash. Only ASCII code is compared.
    """
    line = line.replace('\\', ' ')
    line = ''.join(c for c in line if 32 <= ord(c) < 127)
    return ' '.join(line.split())


def check(mw_path):
    mpl_path = os.path.splitext(mw_path)[0] + '.mpl'
    if not os.path.exists(mpl_path):
        print('%s: no .mpl beside it' % mw_path)
        return True
    a = [normalise(l) for l in code_lines_mw(mw_path)
         if not l.lstrip().startswith('#')]
    b = [normalise(l) for l in code_lines_mpl(mpl_path)]
    a = [l for l in a if l]
    b = [l for l in b if l]
    from collections import Counter
    ca, cb = Counter(a), Counter(b)
    only_mw = sorted((ca - cb).elements())
    only_mpl = sorted((cb - ca).elements())
    if not only_mw and not only_mpl:
        print('%-70s ok (%d code lines)' % (os.path.basename(mw_path), len(a)))
        return True
    print('%-70s DIFFERENT' % os.path.basename(mw_path))
    for l in only_mw[:20]:
        print('   only in .mw : %s' % l[:110])
    for l in only_mpl[:20]:
        print('   only in .mpl: %s' % l[:110])
    if len(only_mw) > 20 or len(only_mpl) > 20:
        print('   ... %d / %d lines in total' % (len(only_mw), len(only_mpl)))
    return False


def main(argv):
    if argv:
        files = argv
    else:
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        files = []
        for dirpath, _, names in os.walk(root):
            if os.sep + 'workdir' in dirpath or os.sep + 'codeexport' in dirpath:
                continue
            files += [os.path.join(dirpath, n) for n in names if n.endswith('.mw')]
        files.sort()
    ok = True
    for f in files:
        ok &= check(f)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
