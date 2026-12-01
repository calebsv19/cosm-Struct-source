"""SS4 file commit boundary and completed derived-bundle visibility."""
import os
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from ss4.bundle import publish_bundle
from ss4.contracts import Refusal
from ss4.storage import Workspace

with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    ws = Workspace(root)
    for operation in ('fsync', 'link'):
        with patch('os.' + operation, side_effect=OSError('before publication')):
            try:
                ws.publish('result', b'complete')
            except OSError:
                pass
            else:
                raise AssertionError(operation)
        assert not list(root.iterdir())
    with patch('os.unlink', side_effect=OSError('after publication')):
        try:
            ws.publish('result', b'complete')
        except Refusal as error:
            assert error.status == 'published_unconfirmed' and error.entity_id == 'result'
        else:
            raise AssertionError('missing published path')
    ws.ensure('result', b'complete')
    assert ws.read('result') == b'complete'
    stage, destination = root / 'stage', root / 'bundle'
    stage.mkdir()
    (stage / 'manifest').write_bytes(b'complete')
    destination.mkdir()
    inode = destination.stat().st_ino
    try:
        publish_bundle(stage, destination)
    except Refusal as error:
        assert error.status == 'conflict'
    else:
        raise AssertionError('empty destination was replaced')
    assert destination.stat().st_ino == inode and not list(destination.iterdir())
    destination.rmdir()
    publish_bundle(stage, destination)
    assert not stage.exists() and (destination / 'manifest').read_bytes() == b'complete'
print('Passed file commit, cleanup, retry and create-only directory publication checks')
