#!/usr/bin/env python3
"""
動画・画面録画・rosbag・計画・起きたことを、撮った時刻で対応させた表を作る.

  source install/setup.bash
  python3 scripts/make_run_index.py          # Drive の 09_写真_動画/ に 試験の対応表.html と .csv を書く

HTML はブラウザで開く。動画をその場で再生でき、起きたことの時刻を押すと、動画がそこへ飛ぶ。
新しい試験をしたら、もう一度実行すると足される。動画やログの名前は変えない。

手で書き足すことは 試験の対応表_メモ.csv (ログの日時, メモ) に書く。このスクリプトは読むだけで、
無いときに見出しだけ作る。ログの日時は、rosbag の名前の 20261228_190858 の部分。

対応のさせ方:
  real.launch.py で録った動画は、rosbag と同じ日時が名前に入っているので、それで対応させる。
  始まりの時刻は、動画と同じ名前の .csv (コマの時刻) から読む。ほかの動画は次のようにする。
  スマホの動画 (HEVC) に入っている時刻は撮り終わり、画面録画 (H.264) は撮り始めなので、そこから
  撮っていた区間を出し、いちばん短い rosbag で半分以上重なるものに対応させる。
  時刻のない画面録画 (前に切り出した _PC.mp4) は、同じ題名の動画に対応させ、最初の手の 1 秒前から
  始まるとみなす。時計のずれで、飛び先は数秒ずれることがある。
"""

import argparse
import base64
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
import csv
from datetime import datetime, timedelta
import html
import io
import json
from pathlib import Path
import re
import struct
from urllib.parse import quote

HOME = Path.home() / '.ros'
DRIVE = Path('/mnt/g/マイドライブ/09_写真_動画')
CAPTURES = next(Path('/mnt/c/Users').glob('*/Videos/画面録画'), Path('画面録画'))
CACHE = HOME / 'mocube/run_index_cache.json'
CACHE_VERSION = 1
NAME = '試験の対応表'
STAMP = re.compile(r'\d{8}_\d{6}')
IR = re.compile(r"\((\d+), '(\w)', (\d+)\)")
# この時刻より前は Windows の時計が 9 時間遅れていた (画面録画の時刻だけに効く)
CLOCK_FIXED = datetime(2026, 12, 18, 14, 16)
QUIET_NODES = ('rosbag2_recorder', 'state_estimator', 'device_manager', 'rviz')


def boxes(data, start, end):
    """MP4 の箱を (種類, 中身の始め, 終わり) で順に返す. data はファイル."""
    while start + 8 <= end:
        data.seek(start)
        size, kind = struct.unpack('>I4s', data.read(8))
        head = 8
        if size == 1:
            size, head = struct.unpack('>Q', data.read(8))[0], 16
        elif size == 0:
            size = end - start
        if size < head:
            return
        yield kind, start + head, min(start + size, end)
        start += size


def video_info(path):
    """動画の {start, end, seconds} を返す. 時刻が入っていなければ start と end は None."""
    created, seconds, phone = None, 0.0, False
    try:
        with open(path, 'rb') as file:
            for kind, begin, end in boxes(file, 0, path.stat().st_size):
                if kind != b'moov':
                    continue
                file.seek(begin)
                body = file.read(end - begin)
                phone = b'hvc1' in body or b'hev1' in body
                for inner, first, _ in boxes(io.BytesIO(body), 0, len(body)):
                    if inner == b'mvhd':
                        layout = '>QQIQ' if body[first] == 1 else '>IIII'
                        made, _, scale, length = struct.unpack_from(layout, body, first + 4)
                        seconds = length / scale
                        if made:
                            created = datetime(1904, 1, 1) + timedelta(seconds=made, hours=9)
    except (OSError, struct.error, ZeroDivisionError) as error:
        print(f'読めない動画: {path.name}: {error}')
    if created is None:
        return {'start': None, 'end': None, 'seconds': seconds}
    length = timedelta(seconds=seconds)
    if phone:
        return {'start': created - length, 'end': created, 'seconds': seconds}
    if created.date() == CLOCK_FIXED.date() and created + timedelta(hours=9) < CLOCK_FIXED:
        created += timedelta(hours=9)
    return {'start': created, 'end': created + length, 'seconds': seconds}


def read_bag(path):
    """Rosbag の {start, end, events} を返す. events は (時刻, レベル, ノード, 文) の並び."""
    from rcl_interfaces.msg import Log
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions

    reader = SequentialReader()
    try:
        reader.open(StorageOptions(uri=path, storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
        meta = reader.get_metadata()
        start = meta.starting_time.nanoseconds / 1e9
        end = start + meta.duration.nanoseconds / 1e9
        reader.set_filter(StorageFilter(topics=['/rosout']))
        events = []
        while reader.has_next():
            _, data, stamp = reader.read_next()
            log = deserialize_message(data, Log)
            if log.level >= 30 or not log.name.startswith(QUIET_NODES):
                events.append((stamp / 1e9, log.level, log.name, log.msg))
    except Exception as error:  # 壊れた録画が 1 つあっても、表は作る
        return {'error': str(error)}
    return {'start': start, 'end': end, 'events': events}


def load_bags(folder):
    """全部の rosbag を読む. 一度読んだものは CACHE から返す. 録画中 (. で始まる) は飛ばす."""
    paths = sorted(p for p in folder.iterdir()
                   if not p.name.startswith('.') and STAMP.search(p.name)
                   and (p.is_dir() or p.suffix == '.mcap'))
    try:
        cache = json.loads(CACHE.read_text(encoding='utf-8'))
        known = cache['bags'] if cache['version'] == CACHE_VERSION else {}
    except (OSError, ValueError, KeyError):
        known = {}
    # 題名は後から変わるので、日時と大きさで見分ける
    keys = {p: f'{STAMP.search(p.name)[0]}:{p.stat().st_size}' for p in paths}
    new = [p for p in paths if keys[p] not in known]
    with ProcessPoolExecutor(6) as pool:
        for path, bag in zip(new, pool.map(read_bag, map(str, new))):
            known[keys[path]] = bag
    CACHE.write_text(json.dumps({'version': CACHE_VERSION, 'bags': known}, ensure_ascii=False),
                     encoding='utf-8')
    runs = []
    for path in paths:
        bag = known[keys[path]]
        stamp = STAMP.search(path.name)[0]
        if 'error' in bag:
            print(f'読めないログ: {path.name}: {bag["error"]}')
            begin = end = datetime.strptime(stamp, '%Y%m%d_%H%M%S')
        else:
            begin, end = (datetime.fromtimestamp(bag[k]) for k in ('start', 'end'))
        runs.append({'stamp': stamp, 'bag': path, 'start': begin, 'end': end,
                     'title': path.name.removesuffix('.mcap').replace(stamp, '').strip('_'),
                     'events': [(datetime.fromtimestamp(t), *rest)
                                for t, *rest in bag.get('events', [])],
                     'videos': [], 'captures': [], 'plans': [], 'logs': []})
    return runs


def match(info, runs):
    """撮っていた区間が半分以上重なる、いちばん短い run を返す. なければ None."""
    if info['start'] is None:
        return None
    found = []
    for run in runs:
        begin = max(info['start'], run['start'] - timedelta(seconds=5))
        end = min(info['end'], run['end'] + timedelta(seconds=10))
        if (end - begin).total_seconds() >= 0.5 * info['seconds']:
            found.append(run)
    return min(found, key=lambda r: r['end'] - r['start'], default=None)


def recorded_start(path):
    """real.launch.py で録った動画の始まりの時刻. 横の .csv から読む. なければ None."""
    try:
        with open(path.with_suffix('.csv'), encoding='utf-8') as f:
            row = next(csv.DictReader(f))
        return datetime.fromtimestamp(float(row['unix_time']) - float(row.get('video_time', 0)))
    except (OSError, StopIteration, KeyError, ValueError):
        return None


def attach_media(runs, folder, captures):
    """動画と画面録画を runs に対応させ、対応しなかったものを返す."""
    files = [p for p in sorted(folder.rglob('*')) if p.suffix.lower() in ('.mp4', '.mov')]
    if captures.is_dir():
        files += sorted(captures.glob('*.mp4'))
    with ThreadPoolExecutor(8) as pool:
        infos = list(pool.map(video_info, files))
    media = [{'path': p, 'capture': p.stem.endswith('_PC') or p.parent == captures, **i}
             for p, i in zip(files, infos)]
    owner, left = {}, []
    stamps = {run['stamp']: run for run in runs}
    for item in sorted(media, key=lambda m: m['start'] is None):  # 時刻のあるものを先に決める
        stamp = STAMP.search(item['path'].name)
        run = stamps.get(stamp[0]) if stamp else None
        started = recorded_start(item['path']) if run else None
        if started:
            item['start'] = started
        else:
            run = match(item, runs)
        if run is None and item['capture'] and item['start'] is None:
            run = owner.get(item['path'].stem.removesuffix('_PC'))
            moves = run and [e for e in run['events'] if re.match(r'\d+/\d+: ', e[3])]
            if moves:
                item['start'] = moves[0][0] - timedelta(seconds=1)
        if run is None:
            left.append(item)
            continue
        owner.setdefault(item['path'].stem, run)
        run['captures' if item['capture'] else 'videos'].append(item)
    return left


def attach_files(runs, drawings, logs):
    """draw_plan の計画と、device_manager のログ (題名のついたもの) を runs に対応させる."""
    for folder in sorted(drawings.glob('*')) if drawings.is_dir() else []:
        stamp = STAMP.match(folder.name)
        if stamp and (folder / 'plan.json').exists():
            made = datetime.strptime(stamp[0], '%Y%m%d_%H%M%S')
            run = next((r for r in runs if r['start'] <= made <= r['end']), None)
            if run:
                run['plans'].append(folder)
    for path in sorted(logs.glob('*_python3_*.log')):
        begun = datetime.fromtimestamp(int(path.stem.rsplit('_', 1)[1]) / 1000)
        for run in runs:
            if abs((begun - run['start']).total_seconds()) < 15:
                run['logs'].append(path)


def outcome(run):
    """計画の結果を '成功'・'失敗'・'' で返す. plan_executor の最後の知らせで決める."""
    result = ''
    for _, level, node, message in run['events']:
        if node == 'plan_executor':
            if level >= 40:
                result = '失敗'
            elif '計画を実行しました' in message:
                result = '成功'
    return result


def explain(message):
    """長い知らせを、読みやすい 1 文にする."""
    missing = IR.findall(message.split('終了時の位置')[0])
    if '受信できていない赤外線' in message and missing:
        faces = '、'.join(f'ID{to} の {face} 面が ID{by} から' for to, face, by in missing)
        return f'赤外線を受信できず: {faces}'
    return message if len(message) <= 160 else message[:160] + '…'


def summary(run):
    """失敗の理由を 1 行で返す. 最後に成功しているか、失敗の知らせがなければ ''."""
    errors = [e for e in run['events'] if e[1] >= 40]
    if not errors or outcome(run) == '成功':
        return ''
    text = errors[-1][3]
    step = re.match(r'(\d+/\d+ 手目): ', text)
    return f'{step[1]}: {explain(text[step.end():])}' if step else explain(text)


def windows_path(path):
    r"""WSL のパスを、Windows で開けるパス (C:\... か \\wsl.localhost\...) にする."""
    parts = Path(path).parts
    if len(parts) > 2 and parts[1] == 'mnt' and len(parts[2]) == 1:
        return parts[2].upper() + ':\\' + '\\'.join(parts[3:])
    return '\\\\wsl.localhost\\Ubuntu-24.04' + str(path).replace('/', '\\')


def url(path, base):
    """HTML から動画を指す URL. 同じフォルダの下なら相対にし、ほかの PC でも開けるようにする."""
    if path.is_relative_to(base):
        return quote(str(path.relative_to(base)))
    return 'file:///' + quote(windows_path(path).replace('\\', '/'), safe='/:')


def thumbnail(path):
    """画像を小さくして HTML に埋め込む文字列にする. 読めなければ ''."""
    from PIL import Image
    try:
        with Image.open(path) as image:
            image = image.convert('RGB')
            image.thumbnail((220, 220))
            buffer = io.BytesIO()
            image.save(buffer, 'JPEG', quality=80)
    except OSError:
        return ''
    return 'data:image/jpeg;base64,' + base64.b64encode(buffer.getvalue()).decode()


STYLE = """
:root{color-scheme:light dark;--line:#8884;--sub:#777}
body{font:15px/1.6 'Yu Gothic UI','Noto Sans CJK JP',sans-serif;margin:0 auto;max-width:1200px;
padding:16px}
h1{font-size:22px;margin:0}h2{font-size:18px;margin:28px 0 8px}h3{font-size:16px;margin:0}
.sub{color:var(--sub);font-size:13px}.bar{position:sticky;top:0;background:Canvas;z-index:1;
padding:10px 0;display:flex;gap:16px;flex-wrap:wrap;align-items:center;
border-bottom:1px solid var(--line)}
input[type=search]{font:inherit;padding:4px 8px;width:min(320px,90vw)}
article{border:1px solid var(--line);border-radius:8px;padding:12px 16px;margin:10px 0}
.ok,.ng{color:#fff;border-radius:4px;padding:1px 8px;font-size:13px;margin-right:6px}
.ok{background:#18794e}.ng{background:#c62a2f}
.memo{border-left:3px solid #b7791f;padding-left:8px;margin:6px 0}
.media{display:flex;gap:12px;flex-wrap:wrap;margin:8px 0}.media figure{margin:0;width:260px}
video{width:260px;height:340px;background:#000;border-radius:4px}
figcaption{font-size:12px;overflow-wrap:anywhere}
ul{list-style:none;padding:0;margin:6px 0}li{overflow-wrap:anywhere}
button{font:inherit;font-variant-numeric:tabular-nums;cursor:pointer}
.warn{color:#b7791f}.error{color:#d13438}code{font-size:12px;overflow-wrap:anywhere}
"""

SCRIPT = """
const box=document.querySelector('#q'),only=document.querySelector('#v');
function filter(){const words=box.value.toLowerCase().split(/\\s+/).filter(Boolean);
document.querySelectorAll('article').forEach(a=>{const t=a.textContent.toLowerCase();
a.hidden=!words.every(w=>t.includes(w))||(only.checked&&!a.querySelector('video'))});
document.querySelectorAll('section').forEach(s=>{
s.hidden=!s.querySelector('article:not([hidden])')})}
box.oninput=only.onchange=filter;filter();
document.addEventListener('click',e=>{const t=e.target.dataset.t;if(!t)return;
e.target.closest('article').querySelectorAll('video[data-start]').forEach(v=>{
const s=t-v.dataset.start;const go=()=>{if(s>=0&&s<=v.duration){v.currentTime=s;v.muted=true;
v.play()}};if(v.readyState)go();else{v.addEventListener('loadedmetadata',go,{once:true});
v.load()}})});
"""


def media_html(items, base):
    """動画の並びを HTML にする."""
    cards = []
    for item in items:
        kind = '画面録画' if item['capture'] else '動画'
        start = f' data-start="{item["start"].timestamp():.1f}"' if item['start'] else ''
        when = f'{item["start"]:%m/%d %H:%M:%S} から、' if item['start'] else ''
        link = html.escape(url(item['path'], base))
        cards.append(
            f'<figure><video controls preload="none" src="{link}"{start}></video><figcaption>'
            f'{kind}: <a href="{link}">{html.escape(item["path"].name)}</a><br>'
            f'<span class="sub">{when}{item["seconds"]:.0f} 秒</span></figcaption></figure>')
    return f'<div class="media">{"".join(cards)}</div>' if cards else ''


def run_html(run, memo, base):
    """試験 1 回分を HTML にする."""
    result = outcome(run)
    badge = {'成功': '<span class="ok">成功</span>', '失敗': '<span class="ng">失敗</span>'}
    parts = [f'<article id="{run["stamp"]}"><h3>{badge.get(result, "")}'
             f'{html.escape(run["title"] or "(題名なし)")}</h3>'
             f'<div class="sub">{run["start"]:%H:%M:%S}〜{run["end"]:%H:%M:%S}'
             f'　ログの日時 {run["stamp"]}</div>']
    if summary(run):
        parts.append(f'<div>{html.escape(summary(run))}</div>')
    if memo:
        parts.append(f'<div class="memo">{html.escape(memo)}</div>')
    parts.append(media_html(run['videos'] + run['captures'], base))
    for folder in run['plans']:
        image = thumbnail(folder / 'shape.png')
        if image:
            parts.append(f'<img src="{image}" alt="描いた絵と、使った形" width="140">')
    if run['events']:
        rows = []
        for when, level, node, message in run['events']:
            kind = 'error' if level >= 40 else 'warn' if level >= 30 else ''
            rows.append(f'<li class="{kind}"><button data-t="{when.timestamp():.1f}">'
                        f'{when:%H:%M:%S}</button> {html.escape(explain(message))} '
                        f'<span class="sub">{html.escape(node)}</span></li>')
        opened = ' open' if len(rows) <= 12 else ''
        parts.append(f'<details{opened}><summary>起きたこと ({len(rows)} 件)</summary>'
                     f'<ul>{"".join(rows)}</ul></details>')
    paths = [('ログ', run['bag'])] + [('計画', p / 'plan.json') for p in run['plans']]
    paths += [('通信のログ', p) for p in run['logs']]
    listed = '<br>'.join(f'{name}: <code>{html.escape(windows_path(p))}</code>'
                         for name, p in paths)
    parts.append(f'<details><summary>ファイルの場所</summary>{listed}</details></article>')
    return ''.join(parts)


def write_html(path, runs, left, memos):
    """新しい日から順に並べた HTML を書く."""
    base, days = path.parent, {}
    for run in sorted(runs, key=lambda r: r['start'], reverse=True):
        days.setdefault(f'{run["start"]:%Y-%m-%d}', []).append(
            run_html(run, memos.get(run['stamp'], ''), base))
    body = ''.join(f'<section><h2>{day}</h2>{"".join(rows)}</section>'
                   for day, rows in days.items())
    left = sorted(left, key=lambda m: m['start'] or datetime.min, reverse=True)
    others = ''.join(f'<article>{media_html([m], base)}</article>' for m in left)
    path.write_text(
        '<!DOCTYPE html><html lang="ja"><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width">'
        f'<title>{NAME}</title><style>{STYLE}</style><h1>{NAME}</h1>'
        f'<div class="sub">{datetime.now():%Y-%m-%d %H:%M} 作成。'
        '時刻のボタンを押すと、動画がそこへ飛びます (数秒ずれることがあります)。</div>'
        '<div class="bar"><input type="search" id="q" placeholder="絞り込み (例: 失敗 ID1)" '
        'aria-label="絞り込み"><label><input type="checkbox" id="v" checked> 動画のあるものだけ'
        f'</label></div>{body}<section><h2>ログと対応しない動画</h2>{others}</section>'
        f'<script>{SCRIPT}</script></html>', encoding='utf-8')


def write_csv(path, runs, left, memos):
    """同じ中身の CSV を書く."""
    with open(path, 'w', encoding='utf-8-sig', newline='') as file:
        out = csv.writer(file)
        out.writerow(['ログの日時', '始め', '終わり', '題名', '結果', '失敗の理由', 'メモ',
                      '動画', '画面録画', 'ログ', '計画'])
        for run in sorted(runs, key=lambda r: r['start']):
            out.writerow([
                run['stamp'], f'{run["start"]:%Y-%m-%d %H:%M:%S}', f'{run["end"]:%H:%M:%S}',
                run['title'], outcome(run), summary(run), memos.get(run['stamp'], ''),
                *(' / '.join(m['path'].name for m in run[k]) for k in ('videos', 'captures')),
                run['bag'].name, ' / '.join(p.name for p in run['plans'])])
        for item in left:
            start = f'{item["start"]:%Y-%m-%d %H:%M:%S}' if item['start'] else ''
            names = ['', item['path'].name] if item['capture'] else [item['path'].name, '']
            out.writerow(['', start, '', '', '', '', '', *names, '', ''])


def load_memos(path):
    """手で書いたメモを {ログの日時: メモ} で返す. ファイルが無ければ見出しだけ作る."""
    if not path.exists():
        path.write_text('ログの日時,メモ\n', encoding='utf-8-sig')
    with open(path, encoding='utf-8-sig', newline='') as file:
        return {row[0].strip(): row[1] for row in csv.reader(file) if len(row) >= 2}


def main():
    """表を作る."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--drive', type=Path, default=DRIVE, help='表を書くフォルダ')
    parser.add_argument('--videos', default='mocube(ラッピニ)', help='その中の動画のフォルダ')
    parser.add_argument('--captures', type=Path, default=CAPTURES, help='画面録画のフォルダ')
    args = parser.parse_args()
    if not (args.drive / args.videos).is_dir():
        parser.error(f'{args.drive / args.videos} がありません (sudo mount /mnt/g が要るかも)')
    runs = load_bags(HOME / 'mocube/bags')
    left = attach_media(runs, args.drive / args.videos, args.captures)
    attach_files(runs, HOME / 'mocube/drawings', HOME / 'log')
    memos = load_memos(args.drive / f'{NAME}_メモ.csv')
    write_html(args.drive / f'{NAME}.html', runs, left, memos)
    write_csv(args.drive / f'{NAME}.csv', runs, left, memos)
    linked = sum(bool(r['videos'] or r['captures']) for r in runs)
    print(f'ログ {len(runs)} 件 (動画つき {linked} 件)、ログと対応しない動画 {len(left)} 本')
    print(windows_path(args.drive / f'{NAME}.html'))


if __name__ == '__main__':
    main()
