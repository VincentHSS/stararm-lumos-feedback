"""Exercise fixed-threshold status without baseline controls or DOM churn."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import test_dashboard_follow_diagnostics as browser_tests

SCENARIO = r'''
  if(scenario==="fixed_idle"){
    run(`
      state.mode="inspect";state.status="connection_idle";state.telemetry_fresh=false;
      state.profile_status.mass_confirmed=true;
      state.connection={...state.connection,state:"idle",mode:"inspect",threshold_mode:"fixed",
        can_start:true,can_stop:false,available_modes:["inspect","follow","monitor","experiment"]};
      delete state.experimental;render();
    `);
    assert.equal(nodes.get("experimentalPanel").hidden,false);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("固定阈值阻尼"));
    assert.ok(nodes.get("experimentalStatus").textContent.includes("未启动"));
    assert.equal(nodes.has("experimentNote"),false);
    assert.equal(nodes.has("modeNote"),false);
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("启动基线已冻结"));
    assert.ok(nodes.get("baseline").textContent.includes("无需启动基线"));
    run('lang="en";translate()');
    run('lang="zh";translate()');
    for(const id of ["baselineAdmissionPanel","localReferencePanel","baselineRecapturePanel","experimentalBaselines","experimentalWarmup"]){
      assert.equal(nodes.get(id).hidden,true,"Idle fixed mode exposed an unused baseline/warmup panel: "+id);
    }
    assert.equal(nodes.get("baselineRecaptureUnloaded").disabled,true);
    assert.equal(nodes.get("recaptureBaseline").disabled,true);
    assert.equal(nodes.get("startFeedback").disabled,false);
    const panel=nodes.get("experimentalPanel");
    run(`
      state.mode="experiment";state.status="active";state.telemetry_fresh=true;stateReceivedAt=nowMs();
      state.connection={...state.connection,state:"active",mode:"experiment",can_start:false,can_stop:true};
      state.experimental={threshold_mode:"fixed",state:"warming_up",reason:"warming_up",
        warmup_s:0.1,warmup_required_s:0.25,ceiling_mw:null};render();
    `);
    assert.equal(nodes.get("experimentalPanel"),panel);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("固定阈值阻尼"));
    assert.ok(nodes.get("experimentalStatus").textContent.includes("模型与滤波预热中"));
    assert.equal(nodes.get("experimentalWarmup").hidden,false);
    assert.equal(nodes.get("baselineRecapturePanel").hidden,true);
    run('lang="en";translate()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Fixed-threshold damping"));
    assert.ok(nodes.get("baseline").textContent.includes("No startup baseline required"));
    run(`
      lang="zh";state.experimental={threshold_mode:"startup_reference",state:"waiting_baseline",
        baseline_frozen:false,baseline_groups:{arm:{frozen:false},gripper:{frozen:false}}};render();
    `);
    assert.equal(run('fixedThresholdMode()'),false,"Connection fallback overrode an explicit current strategy");
    assert.ok(nodes.get("experimentalStatus").textContent.includes("启动基线已冻结: 否"));
    assert.ok(!nodes.get("baseline").textContent.includes("无需启动基线"));
    assert.equal(nodes.get("baselineRecapturePanel").hidden,false);
    assert.equal(nodes.get("experimentalBaselines").hidden,false);
    assert.equal(nodes.get("experimentalWarmup").hidden,true);
    run(`
      state.mode="inspect";state.status="connection_idle";state.telemetry_fresh=false;
      state.connection.state="idle";state.connection.mode="inspect";
      delete state.experimental;state.connection.threshold_mode="unknown";render();
    `);
    assert.equal(run('fixedThresholdMode()'),false);
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("固定阈值阻尼"));
    assert.ok(!nodes.get("baseline").textContent.includes("无需启动基线"));
    assert.equal(nodes.get("baselineRecapturePanel").hidden,false);
    run('delete state.connection.threshold_mode;render()');
    assert.equal(run('fixedThresholdMode()'),false,"Missing strategy was treated as fixed");
    assert.equal(requests.length,0,"Rendering idle or changing status sent a hardware command");
  }else if(scenario==="fixed_threshold"){
    run(`
      state.mode="experiment";state.status="active";state.telemetry_fresh=true;
      stateReceivedAt=nowMs();state.caps_writable=true;state.token="test-local-token";
      state.connection={...state.connection,state:"active",mode:"experiment",can_start:false,
        can_stop:true,available_modes:["inspect","follow","experiment"],can_recapture_baseline:true,
        baseline_recapture:{state:"idle",reason:"not_requested"}};
      state.experimental={threshold_mode:"startup_reference",state:"waiting_baseline",
        reason:"waiting_follower_settled",baseline_frozen:false,
        baseline_groups:{arm:{frozen:false},gripper:{frozen:false}},
        ceiling_mw:null,effective_caps_mw:Array(7).fill(0),
        effective_rise_mw_s:Array(7).fill(100),
        local_reference:{enabled:true,available:true,in_region:true,eligible:true}};
      state.baseline_admission={allowed:false,reason:"waiting_follower_settled",
        axis_names:["J1","J2","J3","J4","J5","J6","gripper"],
        axis_units:["rad","rad","rad","rad","rad","rad","normalized_opening"],
        target:Array(7).fill(0),sent_target:Array(7).fill(0),measured_position:Array(7).fill(0),
        target_error:Array(7).fill(0),target_tolerance:Array(7).fill(0.01),
        arrival_error:Array(7).fill(0),arrival_tolerance:Array(7).fill(0.01),
        blocked_axes:["J2"]};
      render();
    `);
    for(const id of ["baselineAdmissionPanel","localReferencePanel","baselineRecapturePanel","experimentalBaselines"]){
      assert.equal(nodes.get(id).hidden,false,"Legacy panel was unavailable: "+id);
    }
    const inputs=[nodes.get("common"),...Array.from({length:7},(_,i)=>nodes.get("cap"+i))];
    const diagnosticRows=nodes.get("baselineAdmissionRows").children.slice();
    run('$("common").value=1300;$("cap3").value=1001;$("caps").listeners.input()');
    let replacements=0;
    const stableTables=["rows","policyRows","baselineAdmissionRows","localReferenceRows"];
    for(const id of stableTables){
      const body=nodes.get(id),original=body.replaceChildren;
      body.replaceChildren=function(...values){replacements++;return original.call(this,...values);};
    }
    run(`
      state.experimental={...state.experimental,threshold_mode:"fixed",startup_baseline_required:false,
        state:"waiting_native_unlock",reason:"waiting_native_unlock",warmup_s:0,warmup_required_s:0.25};
      render();
    `);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("固定阈值阻尼"));
    assert.ok(nodes.get("experimentalStatus").textContent.includes("等待按钮板释放"));
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("启动基线已冻结"));
    assert.ok(!nodes.get("baseline").textContent.includes("启动基线已冻结"));
    assert.ok(nodes.get("baseline").textContent.includes("本机绑定 policy"));
    for(const id of ["baselineAdmissionPanel","localReferencePanel","baselineRecapturePanel","experimentalBaselines"]){
      assert.equal(nodes.get(id).hidden,true,"Fixed mode exposed a baseline control: "+id);
      assert.equal(nodes.get(id).inert,true);
    }
    assert.equal(nodes.get("baselineRecaptureUnloaded").disabled,true);
    assert.equal(nodes.get("recaptureBaseline").disabled,true);
    run('$("baselineRecaptureUnloaded").checked=true');
    await run('$("recaptureBaseline").listeners.click()');
    assert.equal(requests.length,0,"Fixed mode submitted baseline recapture");
    assert.equal(nodes.get("baselineRecaptureUnloaded").checked,false);
    run('state.experimental.state="waiting_follow_command";state.experimental.reason="waiting_first_follow_command";render()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("首次完整跟随发送"));
    assert.ok(!nodes.get("experimentalReason").textContent.includes("采集"));
    run('state.experimental.state="warming_up";state.experimental.reason="warming_up";state.experimental.warmup_s=0.1;render()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("模型与滤波预热中"));
    assert.equal(nodes.get("experimentalWarmup").hidden,false);
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("0.10 / 0.25 s"));
    run('state.experimental.state="observing_unmeasured";state.experimental.reason="fixed_thresholds_not_measured";render()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("固定阈值未整定"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("阻尼请求保持 0"));
    run('lang="en";translate()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("observing only, damping is 0"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("profile is rebound"));
    run('lang="zh";translate()');
    run('state.experimental.state="active";state.experimental.reason="fixed_threshold_damping";state.experimental.warmup_s=0.25;render()');
    assert.ok(nodes.get("experimentalReason").textContent.includes("逐轴判断剩余力矩"));
    run('lang="en";translate()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Fixed-threshold damping"));
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("Hardware acceptance is incomplete"));
    assert.equal(JSON.stringify(run('Object.keys(copy.zh).sort()')),JSON.stringify(run('Object.keys(copy.en).sort()')));
    for(let i=0;i<8;i++)run('render()');
    assert.equal(replacements,0,"Fixed-mode polls replaced stable table bodies");
    assert.equal(nodes.get("common").value,1300,"Changing strategy overwrote the common-cap draft");
    assert.equal(nodes.get("cap3").value,1001,"Changing strategy overwrote an axis-cap draft");
    for(let i=0;i<inputs.length;i++)assert.equal(inputs[i],nodes.get(i?"cap"+(i-1):"common"));
    run('state.telemetry_fresh=false;render()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Telemetry expired"));
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("Last reported"));
    run(`
      state.telemetry_fresh=true;stateReceivedAt=nowMs();lang="zh";
      state.experimental.threshold_mode="startup_reference";
      state.experimental.startup_baseline_required=true;
      state.experimental.state="waiting_baseline";
      state.experimental.reason="waiting_follower_settled";render();
    `);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("启动基线已冻结: 否"));
    for(const id of ["baselineAdmissionPanel","localReferencePanel","baselineRecapturePanel","experimentalBaselines"]){
      assert.equal(nodes.get(id).hidden,false,"Returning to legacy strategy did not restore: "+id);
    }
    assert.equal(nodes.get("experimentalWarmup").hidden,true);
    assert.equal(nodes.get("baselineRecaptureUnloaded").disabled,false);
    for(let i=0;i<7;i++)assert.equal(diagnosticRows[i],nodes.get("baselineAdmissionRows").children[i]);
    assert.equal(replacements,0,"Strategy transition replaced stable table bodies");
    assert.equal(requests.length,0,"Rendering changed hardware settings");
  }else if(scenario==="partial_tuning"){
    run(`
      state.mode="experiment";state.status="active";state.telemetry_fresh=true;stateReceivedAt=nowMs();
      state.caps={common_mw:1200,axis_mw:Array(7).fill(0)};
      state.requested_mw=Array(7).fill(0);
      state.connection={...state.connection,state:"active",mode:"experiment",threshold_mode:"fixed"};
      state.experimental={threshold_mode:"fixed",state:"partially_measured",
        reason:"fixed_thresholds_partially_measured",fixed_threshold_status:"partially_measured",
        fixed_threshold_ready:false,fixed_threshold_ready_axes:[false,false,false,true,false,false,true],
        warmup_s:1,warmup_required_s:.25,ceiling_mw:null,effective_caps_mw:Array(7).fill(0)};
      render();
    `);
    const panel=nodes.get("experimentalPanel");
    assert.ok(nodes.get("experimentalStatus").textContent.includes("部分轴固定阈值已整定"));
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("实验阻尼运行中"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("只有已整定轴允许请求阻尼"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("功率上限"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("其他轴请求保持 0"));
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("已完成固定阈值整定的轴: J4, 夹爪"));
    assert.equal(nodes.get("baselineRecapturePanel").hidden,true);
    run('lang="en";translate()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Fixed thresholds tuned for some axes"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("Only tuned axes may request damping"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("power caps"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("All other axes keep requests at 0"));
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("Axes with completed fixed-threshold tuning: J4, Gripper"));
    assert.equal(JSON.stringify(run('state.requested_mw')),JSON.stringify(Array(7).fill(0)));
    assert.equal(JSON.stringify(run('state.caps.axis_mw')),JSON.stringify(Array(7).fill(0)));
    run('state.telemetry_fresh=false;render()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Telemetry expired"));
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("Last reported"));
    run('state.experimental.fixed_threshold_ready_axes=Array(7).fill(false);render()');
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("Axes with completed fixed-threshold tuning: None"));
    run('state.experimental.fixed_threshold_ready_axes=[true];render()');
    assert.ok(!nodes.get("experimentalWarmup").textContent.includes("Axes with completed fixed-threshold tuning:"));
    assert.equal(nodes.get("experimentalPanel"),panel);
    assert.equal(JSON.stringify(run('Object.keys(copy.zh).sort()')),JSON.stringify(run('Object.keys(copy.en).sort()')));
    assert.equal(requests.length,0,"Partial tuning status rendering changed hardware settings");
  }else if(scenario==="unmeasured_trial"){
    run(`
      state.mode="inspect";state.status="connection_idle";state.telemetry_fresh=false;
      state.connection={...state.connection,state:"idle",mode:"inspect",threshold_mode:"fixed",
        fixed_threshold_trial_axes:[false,true,true,false,false,false,false],
        available_modes:["inspect","follow","monitor","experiment"]};
      delete state.experimental;render();
    `);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("未启动"));
    assert.ok(nodes.get("experimentalStatus").textContent.includes("未整定试用轴: J2, J3"));
    assert.equal(nodes.get("experimentalWarmup").hidden,true);
    run('lang="en";translate()');
    run(`
      lang="zh";state.mode="experiment";state.status="active";
      state.telemetry_fresh=true;stateReceivedAt=nowMs();
      state.connection.state="active";state.connection.mode="experiment";
      state.experimental={threshold_mode:"fixed",state:"unmeasured_trial",
        reason:"operator_unmeasured_trial",fixed_threshold_status:"partially_measured",
        fixed_threshold_ready:false,fixed_threshold_ready_axes:[true,false,false,true,true,true,true],
        fixed_threshold_trial_axes:[false,true,true,false,false,false,false],
        fixed_threshold_output_axes:Array(7).fill(true),warmup_s:1,warmup_required_s:.25};
      render();
    `);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("未整定阻尼试用"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("模型误差可能触发阻尼"));
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("已完成固定阈值整定的轴: J1, J4, J5, J6, 夹爪"));
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("未整定试用轴: J2, J3"));
    assert.equal(run('state.experimental.fixed_threshold_ready'),false);
    assert.equal(JSON.stringify(run('state.experimental.fixed_threshold_ready_axes')),JSON.stringify([true,false,false,true,true,true,true]));
    run('lang="en";translate()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Untuned damping trial"));
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Untuned trial axes: J2, J3"));
    assert.ok(nodes.get("experimentalReason").textContent.includes("model error may trigger damping"));
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("Axes with completed fixed-threshold tuning: J1, J4, J5, J6, Gripper"));
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("Untuned trial axes: J2, J3"));
    run('state.telemetry_fresh=false;render()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Telemetry expired"));
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("Last reported"));
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("Experimental damping active"));
    run(`
      state.telemetry_fresh=true;stateReceivedAt=nowMs();
      state.experimental.state="warming_up";state.experimental.reason="warming_up";render();
    `);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Model and filters warming up"));
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("Untuned damping trial"));
    run('state.experimental.fixed_threshold_trial_axes=Array(7).fill(false);render()');
    assert.equal(run('fixedThresholdTrialNames().length'),0);
    run('state.experimental.fixed_threshold_trial_axes=[true];render()');
    assert.equal(JSON.stringify(run('Object.keys(copy.zh).sort()')),JSON.stringify(run('Object.keys(copy.en).sort()')));
    assert.equal(requests.length,0,"Trial status rendering changed hardware settings");
  }else if(scenario==="aligned_observer"){
    run(`
      state.connection={...state.connection,threshold_mode:"fixed",dynamics_observer:"aligned_rnea",
        state:"idle",available_modes:["inspect","experiment"]};
      delete state.experimental;render();
    `);
    assert.ok(nodes.get("experimentalStatus").textContent.includes("六轴时序对齐"));
    run(`
      state.mode="experiment";state.status="active";state.telemetry_fresh=true;stateReceivedAt=nowMs();
      state.experimental={threshold_mode:"fixed",dynamics_observer:"aligned_rnea",state:"active",
        reason:"fixed_threshold_damping",warmup_s:1,warmup_required_s:.25};
      state.aligned_dynamics={valid:true,age_s:.018};render();
    `);
    assert.ok(nodes.get("experimentalWarmup").textContent.includes("18.00 ms"));
    run('lang="en";translate()');
    assert.ok(nodes.get("experimentalStatus").textContent.includes("Time-aligned arm dynamics"));
    run('state.experimental.state="warming_up";state.experimental.reason="waiting_history";state.aligned_dynamics={valid:false};render()');
    assert.ok(nodes.get("experimentalReason").textContent.includes("shared six-axis time window"));
    assert.ok(!nodes.get("experimentalWarmup").textContent.includes("18.00 ms"));
    run('state.experimental.dynamics_observer="filtered_acceleration";render()');
    assert.ok(!nodes.get("experimentalStatus").textContent.includes("Time-aligned arm dynamics"));
    assert.equal(requests.length,0,"Observer status rendering sent a hardware command");
  }else if(scenario==="controls"){
'''


@unittest.skipUnless(shutil.which("node"), "Node is required for dashboard checks")
class FixedThresholdUITests(unittest.TestCase):
    def run_scenario(self, scenario):
        marker = '  if(scenario==="controls"){'
        self.assertEqual(browser_tests.HARNESS.count(marker), 1)
        harness = browser_tests.HARNESS.replace(marker, SCENARIO)
        web = Path(__file__).resolve().parents[1] / "src/stararm_lumos_feedback/web"
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "fixed-threshold.cjs"
            script.write_text(harness, encoding="utf-8")
            result = subprocess.run(
                [shutil.which("node"), str(script), str(web / "index.html"), str(web / "app.js"), scenario],
                text=True, capture_output=True, timeout=30,
            )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_fixed_status_hides_baseline_controls_and_preserves_legacy_dom_and_drafts(self):
        self.run_scenario("fixed_threshold")

    def test_idle_fixed_mode_is_visible_before_start_and_yields_to_current_report_or_unknown_mode(self):
        self.run_scenario("fixed_idle")

    def test_aligned_observer_shows_bilingual_model_time_without_changing_settings(self):
        self.run_scenario("aligned_observer")

    def test_partial_tuning_names_only_qualified_axes_without_implying_nonzero_output(self):
        self.run_scenario("partial_tuning")

    def test_unmeasured_trial_is_bilingual_and_does_not_promote_readiness_or_stale_state(self):
        self.run_scenario("unmeasured_trial")
