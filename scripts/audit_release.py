#!/usr/bin/env python3
"""Report Git inventory and publish-sensitive strings without printing matched values."""

import argparse
from collections import Counter, defaultdict
from io import BytesIO
import gzip
import json
from pathlib import Path
import re
import subprocess
import tarfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
MIB = 1024 * 1024
CHECKS = {
    'private_key': re.compile(rb'-----BEGIN (?:[A-Z0-9]+ )*PRIVATE KEY-----'),
    'provider_token': re.compile(rb'(?<![\w-])(?:sk-(?:proj-|svcacct-|ant-api[0-9]+-)?[A-Za-z0-9_-]{24,}|gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{30,}|AKIA[A-Z0-9]{16})(?![\w-])'),
    'key_assignment': re.compile(rb'(?m)^\s*(?:export\s+)?(?:QUADRUPED_AI|OPENAI|DEEPSEEK|ANTHROPIC)_API_KEY\s*=\s*[\x22\x27]?[A-Za-z0-9_+./=-]{16,}'),
    'embedded_url_credentials': re.compile(rb'https?://[^/\s@:\x00]{1,120}:[^/\s@\x00]{1,160}@'),
    'home_path': re.compile(rb'/(?:home|Users)/[A-Za-z0-9_.-]+|/root/[A-Za-z0-9_.-]+|[A-Za-z]:[\\/]Users[\\/][^\\/\s\x00]+'),
    'local_temp_path': re.compile(rb'/tmp/(?:[A-Za-z0-9_.-]+)'),
    'email_address': re.compile(rb'[A-Za-z0-9_.+%-]{1,64}@[A-Za-z0-9.-]{1,125}\.[A-Za-z]{2,20}'),
}
SIGNALS = {
    'private_key': (b'-----BEGIN ',), 'provider_token': (b'sk-', b'gh', b'AKIA'), 'key_assignment': (b'_API_KEY',),
    'embedded_url_credentials': (b'://',), 'home_path': (b'/home/', b'/Users/', b'/root/', b'Users\\'),
    'local_temp_path': (b'/tmp/',), 'email_address': (b'@',),
}
CREDENTIALS = {'private_key', 'provider_token', 'key_assignment', 'embedded_url_credentials'}
ARCHIVE_READ_LIMIT = 256 * MIB


def git(*args):
    return subprocess.check_output(['git', '-C', str(ROOT), *args])


def inspect(data):
    # E-mail and path audits apply to printable metadata; token signatures can also appear in weights.
    positions = {name: len(set(pattern.findall(data))) for name, pattern in CHECKS.items()
                 if any(signal in data for signal in SIGNALS[name])
                 and (name in CREDENTIALS or b'\0' not in data[:8192])}
    return {name: count for name, count in positions.items() if count}


def archive_members(path, data):
    """Read archive members in memory and avoid extracting paths or following links."""
    if path.endswith(('.zip', '.tar.gz', '.tgz', '.gz')):
        reader = BytesIO(data)
        if path.endswith('.zip'):
            with zipfile.ZipFile(reader) as archive:
                for member in archive.infolist():
                    if not member.is_dir():
                        if member.file_size > ARCHIVE_READ_LIMIT:
                            raise ValueError('oversized_member')
                        yield member.filename, archive.read(member)
        elif path.endswith(('.tar.gz', '.tgz')):
            with tarfile.open(fileobj=reader, mode='r|gz') as archive:
                for member in archive:
                    if member.isfile():
                        if member.size > ARCHIVE_READ_LIMIT:
                            raise ValueError('oversized_member')
                        with archive.extractfile(member) as stream:
                            yield member.name, stream.read()
        else:
            with gzip.GzipFile(fileobj=reader) as stream:
                content = stream.read(ARCHIVE_READ_LIMIT + 1)
                if len(content) > ARCHIVE_READ_LIMIT:
                    raise ValueError('oversized_member')
                yield '<gzip payload>', content


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ref', default='HEAD', help='Git tree to audit')
    parser.add_argument('--history', action='store_true', help='Also audit objects reachable from all local refs')
    args = parser.parse_args()
    files = {}
    directories = Counter()
    total = 0
    symlinks = []
    for entry in git('ls-tree', '-rlz', args.ref).split(b'\0'):
        if not entry:
            continue
        fields, raw_path = entry.split(b'\t', maxsplit=1)
        mode, kind, sha, size = fields.decode().split()
        path = raw_path.decode(errors='replace')
        if kind != 'blob':
            continue
        files[path] = (sha, int(size))
        directories[path.split('/')[0]] += int(size)
        total += int(size)
        if mode == '120000':
            symlinks.append(path)

    by_oid = defaultdict(list)
    for path, (oid, _) in files.items():
        by_oid[oid].append(path)
    current_oids = frozenset(by_oid)
    if args.history:
        for item in git('rev-list', '--objects', '--all').splitlines():
            oid, _, name = item.decode(errors='replace').partition(' ')
            if name and oid not in by_oid:
                by_oid[oid].append(name)

    report = {
        'ref': args.ref, 'files': len(files), 'tracked_bytes': total, 'directory_bytes': dict(directories),
        'largest_tracked_files': sorted(((path, size) for path, (_, size) in files.items()),
                                       key=lambda item: item[1], reverse=True)[:12],
        'symlinks': symlinks, 'history_scanned': args.history,
        'findings': {'tree': defaultdict(list), 'history_only': defaultdict(list), 'commit_messages': defaultdict(list)},
        'archive_errors': [], 'git_large_blobs': [],
    }
    checked = Counter()
    with subprocess.Popen(['git', '-C', str(ROOT), 'cat-file', '--batch'], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE) as git_blobs:
        for oid, paths in by_oid.items():
            git_blobs.stdin.write((oid + '\n').encode())
            git_blobs.stdin.flush()
            _, kind, size = git_blobs.stdout.readline().split()
            size = int(size)
            data = git_blobs.stdout.read(size)
            if len(data) != size or git_blobs.stdout.read(1) != b'\n':
                raise RuntimeError('Truncated output from git cat-file')
            if kind != b'blob':
                continue
            scope = 'tree' if oid in current_oids else 'history_only'
            checked[scope] += 1
            if size >= 50 * MIB:
                report['git_large_blobs'].append({'scope': scope, 'paths': paths, 'bytes': size})
            for name, count in inspect(data).items():
                report['findings'][scope][name].extend({'path': path, 'count': count} for path in paths)

            archive = next((p for p in paths if p.endswith(('.zip', '.tar.gz', '.tgz', '.gz'))), None)
            if archive:
                checked['archives'] += 1
                try:
                    for name, content in archive_members(archive, data):
                        checked['archive_members'] += 1
                        for label, count in inspect(content).items():
                            report['findings'][scope][label].append({'path': archive, 'member': name, 'count': count})
                except (OSError, EOFError, ValueError, RuntimeError, zipfile.BadZipFile, tarfile.TarError) as error:
                    report['archive_errors'].append({'path': archive, 'scope': scope, 'error': type(error).__name__})
        git_blobs.stdin.close()
    report['checked'] = dict(checked)
    if args.history:
        messages = git('log', '--all', '-z', '--format=%H%n%B').split(b'\0')
        for entry in filter(None, messages):
            oid, _, message = entry.partition(b'\n')
            for label, count in inspect(message).items():
                report['findings']['commit_messages'][label].append({'commit': oid.decode(), 'count': count})
        identities = git('log', '--all', '--format=%ae%x00%ce').splitlines()
        mailboxes = {email for row in identities for email in row.split(b'\0') if email}
        names = git('log', '--all', '--format=%an%x00%cn').splitlines()
        report['git_identity_counts'] = {'unique_name_fields': len({name for row in names for name in row.split(b'\0') if name}),
                                         'unique_email_fields': len(mailboxes),
                                         'github_noreply': sum(email.endswith(b'@users.noreply.github.com') for email in mailboxes)}
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 1 if report['archive_errors'] or any(report['findings'][s].get(k) for s in report['findings'] for k in CREDENTIALS) else 0


if __name__ == '__main__':
    raise SystemExit(main())
