"""Real executable/DDS integration; synthetic inputs, no hardware interfaces."""
import json,os,subprocess,sys
from pathlib import Path

def test_navigation_closed_loop_and_faults(tmp_path):
    root=Path(__file__).parents[1]
    result=subprocess.run([sys.executable,str(root/'tools/offline_validation.py'),
        '--executable',os.environ['NAV_EXEC'],'--config',str(root/'config/runtime.yaml'),
        '--site',str(root/'config/offline_site.yaml'),'--domain','89','--output',str(tmp_path/'audit')],
        capture_output=True,text=True,timeout=55,env={**os.environ,'ROS_LOG_DIR':str(tmp_path/'roslog')})
    assert result.returncode==0,result.stdout+'\n'+result.stderr+'\n'+(tmp_path/'audit/node.log').read_text()
    report=json.loads((tmp_path/'audit/report.json').read_text())
    assert report['passed'] is True
    assert len(report['checks'])==15
    assert all(item['passed'] for item in report['checks'].values())
    assert report['model_goal_error_m']<=.03
