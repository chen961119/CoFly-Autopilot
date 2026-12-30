"""Rebuild Compare.html from all native samples and the adjacent HTML template."""
import gzip
import base64
import csv
import json
import re
from pathlib import Path
import sys
from chart_data import channels

def build(root):
    with (root/'tables/conditions.csv').open(encoding='utf-8-sig') as f:
        rows=list(csv.DictReader(f))
    assert len(rows)==93
    def blob(row):
        idx=row['编号']
        data=channels(root,row,None,None)
        raw=json.dumps(data,allow_nan=False,separators=(',',':')).encode('utf8')
        payload=base64.b64encode(gzip.compress(raw,compresslevel=3,mtime=0)).decode('ascii')
        return f'<script type="application/octet-stream" id="raw{idx}">{payload}</script>'
    template=Path(__file__).with_name('compare_template.html').read_text(encoding='utf8')
    markup=template.replace('__CSS__',(root/'report.css').read_text(encoding='utf8'))
    markup=markup.replace('__ROWS__',json.dumps(rows,ensure_ascii=False))
    assert '__BLOBS__' in markup
    before,after=markup.split('__BLOBS__')
    draft=root/'Compare.partial'
    with draft.open('w',encoding='utf8',newline='') as f:
        f.write(before)
        for row in rows:f.write(blob(row)+'\n')
        f.write(after)
    draft.replace(root/'Compare.html')
    print('Bundled 93 complete data series.')
if __name__=='__main__':build(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parents[4])
