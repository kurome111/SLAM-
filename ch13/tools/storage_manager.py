#!/usr/bin/env python3
"""Explicit, manifest-scoped retention and verified legacy cache restoration."""
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

def size(path):
    return sum(p.stat().st_size for p in path.rglob('*') if p.is_file() and not p.is_symlink())

def restore(value):
    value=Path(value).expanduser().resolve()
    archive=value if value.is_file() else value/'keyframe-cache.tar.gz'
    directory=archive.parent;manifest=directory/'keyframe-cache.manifest.json'
    if not manifest.is_file():raise RuntimeError('缺少归档校验清单，拒绝直接解包。')
    expected=json.loads(manifest.read_text())
    required=sum(x['size'] for x in expected.values())
    if shutil.disk_usage(directory).free<required+512*2**20:raise RuntimeError('恢复缓存的空间不足。')
    # Verify names and every member before writing anything into the directory.
    with tarfile.open(archive,'r|gz') as stream:
        seen=set()
        for member in stream:
            if member.name not in expected or Path(member.name).name!=member.name or not member.isfile():raise RuntimeError('非法归档成员')
            blob=stream.extractfile(member).read();item=expected[member.name]
            if len(blob)!=item['size'] or hashlib.sha256(blob).hexdigest()!=item['sha256']:raise RuntimeError('归档校验失败')
            seen.add(member.name)
        if seen!=set(expected):raise RuntimeError('归档成员不完整')
    with tarfile.open(archive,'r|gz') as stream:
        for member in stream:
            target=directory/member.name
            if target.exists():
                if target.is_symlink() or hashlib.sha256(target.read_bytes()).hexdigest()!=expected[member.name]['sha256']:raise RuntimeError(f'拒绝覆盖现有文件 {target}')
                continue
            temporary=target.with_name(target.name+'.restore-partial')
            with temporary.open('xb') as out:shutil.copyfileobj(stream.extractfile(member),out)
            temporary.replace(target)
    print(f'已校验并恢复 {len(expected)} 个缓存文件；压缩归档保留在 {archive}')

def storage_main(args,project):
    disk=shutil.disk_usage(project)
    print(f'磁盘可用 {disk.free/2**30:.2f} GiB / 总计 {disk.total/2**30:.1f} GiB')
    if args.restore_cache:restore(args.restore_cache);return
    for p in [project/'results',project/'maps',project/'V1_01_easy',project/'V1_02_medium',project/'V1_03_difficult']:
        if p.is_dir():print(f'{size(p)/2**30:8.3f} GiB  {p}')
    root=args.root.expanduser().resolve()
    if not root.exists():print(f'还没有新运行目录：{root}');return
    if args.keep_last<0:raise RuntimeError('--keep-last 不能为负数')
    candidates=[]
    for child in root.iterdir():
        if child.is_symlink() or not child.is_dir():continue
        manifest=child/'manifest.json'
        try:data=json.loads(manifest.read_text())
        except (OSError,ValueError):continue
        if data.get('schema')!='ch13-run-v1' or data.get('pinned') or (child/'.active').exists() or data.get('status')=='running':continue
        candidates.append((data.get('created_at',''),child))
    candidates.sort(reverse=True)
    if not args.prune:
        for _,p in candidates:print(f'{size(p)/2**20:8.1f} MiB  {p.name}')
        print('清理预览：./run.sh storage --prune --keep-last 3；确认列表后加 --apply。只清理由新入口生成且未保护的历史运行。')
        return
    selected=candidates[args.keep_last:]
    if not selected:print('没有满足条件的历史运行需要清理。');return
    total=0
    for _,p in selected:
        total+=size(p);print(('删除 ' if args.apply else '将删除 ')+str(p))
        if args.apply:
            if p.parent.resolve()!=root or p.is_symlink():raise RuntimeError('运行目录边界检查失败')
            shutil.rmtree(p)
    print(('已释放 ' if args.apply else '预计释放 ')+f'{total/2**30:.2f} GiB')
    if not args.apply:print('当前是预览，没有删除任何运行。')
