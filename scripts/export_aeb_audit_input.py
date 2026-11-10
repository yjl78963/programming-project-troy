#!/usr/bin/env python3
"""Copy only five analysis topics into a new small bag; source recordings stay read-only."""
import argparse
from collections import Counter
import hashlib
from html import escape
import json
from pathlib import Path
import sqlite3
import sys
import tempfile
import zipfile

ROOT=Path(__file__).resolve().parents[1]
if (ROOT/'src/pp_safety').is_dir():sys.path.insert(0,str(ROOT/'src/pp_safety'))
from audit_aeb_attitude import messages, TOPICS


def export(source,out):
    bag=out/'bag';bag.mkdir();target=bag/'aeb_input.db3'
    source_files=[source] if source.is_file() else [*source.glob('*.db3'),*source.glob('*.mcap')]
    before={str(p):dict(bytes=p.stat().st_size,mtime_ns=p.stat().st_mtime_ns) for p in source_files}
    counts=Counter();ids={};kinds={};digest=hashlib.sha256();first=None;last=None
    with sqlite3.connect(target) as db:
        db.executescript('''CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT NOT NULL,type TEXT NOT NULL,
          serialization_format TEXT NOT NULL,offered_qos_profiles TEXT NOT NULL);
          CREATE TABLE messages(id INTEGER PRIMARY KEY,timestamp INTEGER NOT NULL,topic_id INTEGER NOT NULL,data BLOB NOT NULL);
          CREATE INDEX timestamp_idx ON messages(timestamp ASC);''')
        for name,kind,data,timestamp in messages(source):
            if name in kinds and kinds[name]!=kind:raise ValueError('TOPIC_TYPE_CONFLICT:'+name)
            if timestamp<0:raise ValueError('NEGATIVE_RECORDING_TIMESTAMP')
            if name not in ids:
                ids[name]=len(ids)+1;kinds[name]=kind
                db.execute('INSERT INTO topics VALUES(?,?,?,?,?)',(ids[name],name,kind,'cdr',''))
            db.execute('INSERT INTO messages(timestamp,topic_id,data) VALUES(?,?,?)',(timestamp,ids[name],data))
            counts[name]+=1;first=timestamp if first is None else min(first,timestamp);last=timestamp if last is None else max(last,timestamp)
            digest.update(name.encode()+kind.encode()+timestamp.to_bytes(8,'little')+len(data).to_bytes(8,'little')+data)
    missing=[name for name in ('/ego/state','/planning/aeb_status') if not counts[name]]
    if missing:raise ValueError('REQUIRED_TOPICS_NOT_RECORDED:'+','.join(missing))
    after={str(p):dict(bytes=p.stat().st_size,mtime_ns=p.stat().st_mtime_ns) for p in source_files}
    if before!=after:raise ValueError('SOURCE_CHANGED_DURING_EXPORT')
    metadata=dict(rosbag2_bagfile_information=dict(version=5,storage_identifier='sqlite3',
        duration=dict(nanoseconds=last-first),starting_time=dict(nanoseconds_since_epoch=first),message_count=sum(counts.values()),
        topics_with_message_count=[dict(topic_metadata=dict(name=n,type=kinds[n],serialization_format='cdr',offered_qos_profiles=''),message_count=counts[n]) for n in sorted(ids)],
        compression_format='',compression_mode='',relative_file_paths=['aeb_input.db3'],
        files=[dict(path='aeb_input.db3',starting_time=dict(nanoseconds_since_epoch=first),
                    duration=dict(nanoseconds=last-first),message_count=sum(counts.values()))]))
    (bag/'metadata.yaml').write_text(json.dumps(metadata,indent=2)+'\n')
    manifest=dict(status='filtered_original_recording_input',source_bag=str(source),source_files=before,
        selected_topics=sorted(TOPICS),message_counts=dict(counts),selected_serialized_messages_sha256=digest.hexdigest(),
        source_files_stat_unchanged=True,serialized_messages_modified=False,source_origin_independently_verified=False,
        note='Only provided recording bytes are copied. Export is not a replay or analysis conclusion; experiment provenance remains operator-supplied.')
    (out/'source_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    archive=out/'aeb_audit_input.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=9) as z:
        for path in (target,bag/'metadata.yaml',out/'source_manifest.json'):z.write(path,arcname=str(path.relative_to(out)))
    with zipfile.ZipFile(archive) as z:
        if z.testzip() is not None:raise ValueError('ZIP_CRC_FAILED')
    return dict(status='ready',exported_bag=str(bag),package_zip=str(archive),package_bytes=archive.stat().st_size,
        package_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),message_counts=dict(counts),
        actual_AEB_case_identity_verified=False,attitude_cause_confirmed=False,source_manifest=str(out/'source_manifest.json'))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bag',type=Path,required=True)
    p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/aeb_audit_input')
    args=p.parse_args();args.output_root=args.output_root.expanduser();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='aeb_input_',dir=args.output_root))
    try:result=export(args.bag.expanduser().resolve(strict=True),out);code=0
    except Exception as error:result=dict(status='error',error=type(error).__name__+':'+str(error));code=2
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    (out/'index.html').write_text('<meta charset="utf-8"><h1>AEB analysis input export</h1><pre>'+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    if code==0:print('PACKAGE_ZIP='+result['package_zip'],flush=True)
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+('AEB_AUDIT_INPUT_READY' if code==0 else 'AEB_AUDIT_INPUT_ERROR'),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
