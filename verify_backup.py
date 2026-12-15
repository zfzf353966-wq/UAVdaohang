"""Verify every archived file against the original SHA-256 manifest."""
import hashlib
import io
import json
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parent


class PartsReader(io.RawIOBase):
    def __init__(self, paths):
        self.paths = iter(paths)
        self.current = None

    def readable(self):
        return True

    def readinto(self, buffer):
        while True:
            if self.current is None:
                path = next(self.paths, None)
                if path is None:
                    return 0
                self.current = path.open('rb')
            n = self.current.readinto(buffer)
            if n:
                return n
            self.current.close()
            self.current = None

    def close(self):
        if self.current is not None:
            self.current.close()
        super().close()


def digest(stream):
    h = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b''):
        h.update(block)
    return h.hexdigest()


def main():
    metadata = json.loads((ROOT / 'snapshot/snapshot.json').read_text())
    parts = sorted((ROOT / 'snapshot').glob('UAVdaohang.tar.gz.part*'))
    assert len(parts) == metadata['parts'], 'Missing archive parts'
    assert sum(p.stat().st_size for p in parts) == metadata['bytes']
    with io.BufferedReader(PartsReader(parts)) as stream:
        assert digest(stream) == metadata['sha256'], 'Archive SHA-256 mismatch'
    expected = {x['path']: x for x in json.loads(
        (ROOT / 'original_files_manifest.json').read_text())}
    seen = set()
    hashes = {}
    with io.BufferedReader(PartsReader(parts)) as stream:
        with tarfile.open(fileobj=stream, mode='r|gz') as archive:
            for member in archive:
                if member.isdir():
                    continue
                relative = str(Path(member.name).relative_to('UAVdaohang'))
                record = expected[relative]
                if member.issym():
                    assert member.linkname == record['symlink'], relative
                elif member.islnk():
                    target = str(Path(member.linkname).relative_to('UAVdaohang'))
                    assert hashes[target] == record['sha256'], relative
                    hashes[relative] = hashes[target]
                elif member.isfile():
                    assert member.size == record['size'], relative
                    result = digest(archive.extractfile(member))
                    assert result == record['sha256'], relative
                    hashes[relative] = result
                else:
                    raise RuntimeError(f'Unsupported archive member: {member.name}')
                seen.add(relative)
    assert seen == set(expected), 'Archive manifest file list differs'
    print(f'PASS: snapshot and all {len(seen)} files/symlinks verified.')


if __name__ == '__main__':
    main()
