"""Exercise parameter editing without sending hardware commands."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import test_dashboard_follow_diagnostics as browser_tests

SCENARIO = r'''
  if(scenario==="tuning"){
    assert.equal(nodes.has("experimentNote"),false);
    assert.equal(nodes.has("modeNote"),false);
    assert.equal(nodes.has("startupPoseNote"),false);
    assert.equal(nodes.has("powerNote"),false);
    assert.equal(nodes.has("viewerHint"),false);
    assert.equal(nodes.has("displaySmoothing"),false);
    assert.equal(nodes.get("saveTuning").disabled,true);
    assert.equal(nodes.get("teleopFields").children.length,0);
    run(`
      state.connection.state="stopped";state.status="stopped";
      state.tuning={editable:true,reason:"ready",directions:[-1,1,1,1,-1,-1],
        teleop:{max_speed_deg_per_sec:100,max_target_step_deg:2,filter_min_cutoff_hz:5,filter_beta:.15,control_rate_hz:100,status_rate_hz:5,gripper_max_speed_mm_s:60},
        teleop_schema:[
          {key:"max_speed_deg_per_sec",label_zh:"最大跟随速度",label_en:"Maximum following speed",unit:"°/s",min:1,max:100,step:1},
          {key:"max_target_step_deg",label_zh:"单次目标步长",label_en:"Target step",unit:"°",min:.1,max:2,step:.1},
          {key:"filter_min_cutoff_hz",label_zh:"滤波截止频率",label_en:"Filter cutoff",unit:"Hz",min:.01,max:100,step:.01},
          {key:"filter_beta",label_zh:"滤波响应系数",label_en:"Filter beta",unit:"",min:0,max:10,step:.01},
          {key:"control_rate_hz",label_zh:"控制频率",label_en:"Control rate",unit:"Hz",min:60,max:100,step:1},
          {key:"status_rate_hz",label_zh:"状态刷新频率",label_en:"Status refresh rate",unit:"Hz",min:1,max:20,step:1},
          {key:"gripper_max_speed_mm_s",label_zh:"夹爪跟随速度",label_en:"Gripper following speed",unit:"mm/s",min:1,max:80,step:"any"}
        ],
        policy_schema:[{key:"filter_s",label_zh:"残差滤波",label_en:"Residual filter",unit:"s",min:0,max:1,step:.01},
          {key:"velocity_margin",label_zh:"速度余量",label_en:"Velocity margin",unit:"Nm/(rad/s)",unit_gripper:"Nm/(opening/s)",min:0,max:100,step:.001}],
        policy:Array.from({length:7},()=>({filter_s:.08,velocity_margin:0}))};
      state.token="test-local-token";render();
    `);
    assert.equal(nodes.get("teleopFields").children.length,7);
    assert.equal(nodes.get("policyRows").children.length,2);
    const cutoff=nodes.get("teleop_filter_min_cutoff_hz"),arm=nodes.get("policy_filter_s_1"),gripper=nodes.get("policy_velocity_margin_6");
    assert.equal(cutoff.value,"5");assert.equal(cutoff.disabled,false);
    assert.equal(nodes.get("direction0").value,"-1");assert.equal(nodes.get("direction1").disabled,false);
    assert.equal(nodes.has("direction6"),false,"Gripper direction must stay independent");
    assert.equal(nodes.get("teleop_control_rate_hz").min,"60");
    assert.ok(gripper["aria-label"].includes("opening/s"));
    assert.equal(nodes.get("saveTuning").disabled,true,"An unchanged form should not save");
    assert.equal(nodes.get("tuningStatus").textContent,"保存后下次启动生效");
    run('$("teleop_filter_min_cutoff_hz").value="6.25";$("policy_filter_s_1").value="0.13";$("direction1").value="-1";$("tuningForm").listeners.input()');
    assert.equal(nodes.get("saveTuning").disabled,false);
    run('state.tuning.teleop.filter_min_cutoff_hz=8;render();lang="en";translate();render()');
    assert.equal(cutoff,nodes.get("teleop_filter_min_cutoff_hz"),"Polling rebuilt focused input");
    assert.equal(arm,nodes.get("policy_filter_s_1"));
    assert.equal(cutoff.value,"6.25","Polling or language change lost draft");
    assert.equal(arm.value,"0.13");assert.equal(run('tuningDirty'),true);
    assert.equal(nodes.get("direction1").value,"-1","Polling lost direction draft");
    assert.ok(nodes.get("direction1")["aria-label"].includes("Teleoperation direction"));
    assert.ok(cutoff["aria-label"].includes("Filter cutoff"));
    run('state.connection.state="active";state.status="active";render()');
    assert.equal(cutoff.disabled,true);assert.equal(nodes.get("saveTuning").disabled,true);
    assert.equal(nodes.get("direction1").disabled,true);
    await run('$("tuningForm").listeners.submit({preventDefault(){}})');
    assert.equal(requests.length,0,"Running session submitted tuning");
    assert.equal(cutoff.value,"6.25");
    run('state.connection.state="stopping";state.status="stopped";render()');
    assert.equal(cutoff.disabled,true,"Stopping was editable");
    run('state.connection.state="stopped";render();$("teleop_control_rate_hz").value="30"');
    await run('$("tuningForm").listeners.submit({preventDefault(){}})');
    assert.equal(requests.length,0,"Dynamic frequency minimum was ignored");
    run('$("teleop_control_rate_hz").value="80"');
    run(`fetch=async(path,options)=>{
      assert.equal(path,"/api/tuning");assert.equal(options.headers["X-Feedback-Token"],"test-local-token");
      const payload=JSON.parse(options.body);requests.push(payload);
      assert.deepEqual(Object.keys(payload).sort(),["directions","policy","teleop"]);
      assert.equal(payload.teleop.filter_min_cutoff_hz,6.25);assert.equal(payload.teleop.control_rate_hz,80);
      assert.equal(payload.policy.length,7);assert.equal(payload.policy[1].filter_s,.13);
      assert.deepEqual(payload.directions,[-1,-1,1,1,-1,-1]);assert.equal(payload.teleop.gripper_max_speed_mm_s,60);
      return {ok:false,json:async()=>({code:"session_running",error:"Stop the session first"})};
    }`);
    await run('$("tuningForm").listeners.submit({preventDefault(){}})');
    assert.equal(requests.length,1);assert.equal(run('tuningDirty'),true);assert.equal(cutoff.value,"6.25");
    run(`fetch=async(path,options)=>{
      assert.equal(path,"/api/tuning");const payload=JSON.parse(options.body);requests.push(payload);
      return {ok:true,json:async()=>({...state.tuning,...payload})};
    }`);
    await run('$("tuningForm").listeners.submit({preventDefault(){}})');
    assert.equal(requests.length,2);assert.equal(run('tuningDirty'),false);
    assert.equal(run('state.tuning.teleop.filter_min_cutoff_hz'),6.25);
    assert.equal(run('state.policy[1].filter_s'),.13);
    assert.equal(run('state.tuning.directions[1]'),-1);
    assert.equal(nodes.get("tuningResult").textContent,"Parameters saved");
    run('$("teleop_filter_beta").value=".9";$("tuningForm").listeners.input();pageConnected=false;render()');
    assert.equal(nodes.get("teleop_filter_beta").disabled,true);
    await run('$("tuningForm").listeners.submit({preventDefault(){}})');
    assert.equal(requests.length,2,"Offline form submitted tuning");
    run('$("resetTuning").listeners.click();pageConnected=true;render()');
    assert.equal(nodes.get("teleop_filter_beta").value,"0.15");
    assert.equal(run('tuningDirty'),false);
    assert.equal(JSON.stringify(run('Object.keys(copy.zh).sort()')),JSON.stringify(run('Object.keys(copy.en).sort()')));
    console.log("TUNING_UI_OK");
  }else if(scenario==="controls"){
'''


@unittest.skipUnless(shutil.which("node"), "Node is required for dashboard checks")
class DashboardTuningUITests(unittest.TestCase):
    def test_drafts_schema_units_idle_only_saving_and_exact_request(self):
        marker = '  if(scenario==="controls"){'
        self.assertEqual(browser_tests.HARNESS.count(marker), 1)
        harness = browser_tests.HARNESS.replace(marker, SCENARIO)
        web = Path(__file__).resolve().parents[1] / "src/stararm_lumos_feedback/web"
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "tuning.cjs"
            script.write_text(harness, encoding="utf-8")
            result = subprocess.run(
                [shutil.which("node"), str(script), str(web / "index.html"), str(web / "app.js"), "tuning"],
                text=True, capture_output=True, timeout=30,
            )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("TUNING_UI_OK", result.stdout)
