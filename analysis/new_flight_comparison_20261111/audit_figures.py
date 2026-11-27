"""Run the source, PDF text and rendered collision audit tools in-process."""
import contextlib
import io
import json
from pathlib import Path
import runpy
import sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.append(str(ROOT/'tmp/paper_plot_deps'))
SKILL=Path.home()/'.codex/skills/nature-figure/scripts'


def run(tool,args,name):
    stdout,stderr=io.StringIO(),io.StringIO()
    previous=sys.argv
    code=0
    try:
        sys.argv=[str(SKILL/tool)]+[str(a) for a in args]
        with contextlib.redirect_stdout(stdout),contextlib.redirect_stderr(stderr):
            try:runpy.run_path(str(SKILL/tool),run_name='__main__')
            except SystemExit as error:code=error.code or 0
    finally:sys.argv=previous
    (HERE/'figures'/name).write_text(stdout.getvalue()+stderr.getvalue(),encoding='utf-8')
    return code


def main():
    results={'source':run('validate_figure.py',[HERE/'make_figures.py','--json'],'source_audit.json')}
    for name in ('spatial_prediction','prediction_components'):
        path=HERE/'figures'/name
        results[name+'_text']=run('audit_pdf_text.py',[str(path)+'.pdf','--min-pt','5','--json'],name+'.text_audit.json')
        results[name+'_collision']=run('audit_figure_collisions.py',[str(path)+'.pdf',
            '--json-out',str(path)+'.collision_audit.json','--overlay-pdf',str(path)+'.collision_overlay.pdf'],name+'.collision_log.txt')
    (HERE/'figures/qa_exit_codes.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
    print(json.dumps(results,indent=2))


if __name__=='__main__':main()
