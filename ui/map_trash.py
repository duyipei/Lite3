"""Reversible, local-only removal of a managed map set."""
import os
from pathlib import Path
import tempfile
import yaml


def move_to_trash(path, maps):
    library = maps/'factory'
    trash = maps/'trash'
    if path.parent != library or path.suffix != '.yaml' or any(
            p.is_symlink() for p in (maps, library, trash)):
        raise ValueError('仅允许移入本地地图库中的地图')
    files = [path.with_suffix(ext) for ext in ('.yaml', '.pgm', '.pcd')]
    if any(p.is_symlink() or not p.is_file() for p in files):
        raise ValueError('地图三件套不完整或含符号链接，已取消删除')
    image = files[1]
    for meta in library.iterdir():
        if meta.suffix.lower() not in ('.yaml','.yml'):
            continue
        try:
            ref = (library/yaml.safe_load(meta.read_text())['image']).resolve()
        except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
            raise ValueError('无法核对地图引用 '+meta.name) from error
        if meta==path and ref!=image.resolve():
            raise ValueError('此地图引用了其他图像，已取消删除')
        if meta!=path and ref==image.resolve():
            raise ValueError('图像还被 '+meta.name+' 使用，已取消删除')
    trash.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=path.stem+'_',dir=str(trash)))
    moved = []
    try:
        for source in files:
            source.rename(folder/source.name)
            moved.append(source)
    except OSError as error:
        for source in reversed(moved):
            if not os.path.lexists(source):
                (folder/source.name).rename(source)
        raise OSError('移动未完成，请检查 '+str(folder)) from error
    return folder
