"""Rebuild the local result viewer and clickable report in the SIL archive."""
from pathlib import Path
import csv
import json
import subprocess
import sys

HERE = Path(__file__).resolve().parent

def gallery(folder):
    with (folder/'tables/conditions.csv').open(encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    keys = [r['编号'] for r in rows]
    assert keys == [f'{i:02d}' for i in range(1,94)]
    comparisons = {}
    for a,b in [(1,2),(8,9),(15,20),(21,22),(30,32),(43,44),(45,75),
                (76,77),(78,82),(87,88),(89,92),(3,4),(10,11),(23,29),(33,41),(35,36),(19,20)]:
        comparisons[a]=b
        comparisons[b]=a
    comparisons.update({23:29,26:23,33:41,36:35,37:36,38:36,39:41,82:86,93:32,20:15,
                        5:2,6:3,7:4,12:9,13:10,14:11,25:26,89:82})
    pairs = {}
    for i,key in enumerate(keys,1):
        ref = comparisons.get(i)
        if ref is None:
            ref = next(a for end,a in [(7,1),(14,8),(20,15),(29,22),(42,32),(75,44),(86,82),(92,89)] if i<=end)
        assert ref!=i
        for col in ('场景','油门','时长_s'):
            assert rows[ref-1][col]==rows[i-1][col],(i,ref,col)
        pairs[key]=keys[ref-1]
        for ext in ('.png','.fig'):
            assert (folder/'original'/(key+ext)).is_file()
    links = ''.join(f'<a href="#run{k}">{k}</a>' for k in keys)
    markup=(HERE/'gallery_template.html').read_text(encoding='utf8')
    for key,val in [('CSS',(folder/'report.css').read_text(encoding='utf8')),('ROWS',json.dumps(rows,ensure_ascii=False)),('PAIRS',json.dumps(pairs)),('LINKS',links)]:
        markup=markup.replace('__'+key+'__',val)
    (folder/'Gallery.html').write_text(markup,encoding='utf8')

def build(folder):
    gallery(folder)
    subprocess.run(['pandoc','Report.md','-f','markdown+pipe_tables+header_attributes-smart',
                    '-t','html5','--standalone','--embed-resources','--css=report.css',
                    '--metadata','pagetitle=柔性三机 SIL 七组对照','-o','Report.html'],cwd=folder,check=True)
    p=folder/'Report.html'
    s=p.read_text(encoding='utf8').replace('<body>', '<body id="start"><a href="#start" id="home">回到目录</a>').replace('<html xmlns=','<html lang="zh-CN" xmlns=')
    s=s.replace('</head>',"""<style>
    figure img{cursor:zoom-in;width:100%}
    dialog{border:0;padding:0;max-width:96vw;width:96vw;max-height:94vh;overflow:auto;overscroll-behavior:contain}
    dialog::backdrop{background:#0b2339cc}dialog img{display:block;width:max(100%,1600px);max-width:none;cursor:zoom-out}
    dialog button{position:fixed;top:3vh;right:3vw;z-index:1}
    </style></head>""")
    s=s.replace('</body>',"""<dialog id="large"><button type="button">关闭 ×</button><img alt=""></dialog>
    <script>
    const d=document.getElementById('large');
    if(typeof d.showModal==='function'){
      for(const img of document.querySelectorAll('figure img')){
        img.tabIndex=0;img.title='单击放大';
        img.onclick=()=>{const p=d.querySelector('img');p.src=img.src;p.alt=img.alt;d.showModal();d.scrollTo(0,0)};
        img.onkeydown=e=>{if(e.key==='Enter')img.click()};
      }
      d.onclick=()=>d.close();
    }
    </script></body>""")
    print('Report includes',s.count('data:image/'),'embedded figures')
    p.write_text(s,encoding='utf8')

if __name__=='__main__':
    build(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else HERE.parents[3])
