"""Measured/residual torque stays display-only and respects model/data validity."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


@unittest.skipUnless(shutil.which("node"), "Node is required for viewer presentation checks")
class ViewerTorqueTests(unittest.TestCase):
    def test_heat_freshness_labels_and_cpu_materials_preserve_pose(self):
        web = Path(__file__).resolve().parents[1] / "src/stararm_lumos_feedback/web"
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "torque.mjs"
            script.write_text(r"""
import assert from 'node:assert/strict';
import {pathToFileURL} from 'node:url';
globalThis.window={devicePixelRatio:1, location:{href:'http://127.0.0.1:8767/',origin:'http://127.0.0.1:8767'},dispatchEvent(){}};
globalThis.CustomEvent=class{constructor(type,options){this.type=type;this.detail=options?.detail;}};
const gridStrokes=[];
const context={clearRect(){},fillRect(){},beginPath(){},closePath(){},moveTo(){},lineTo(){},fill(){},stroke(){if(["#d4deed","#e9eef5"].includes(this.strokeStyle))gridStrokes.push(this.strokeStyle);},fillText(){},roundRect(){},measureText(v){return {width:v.length*8};},createLinearGradient(){return {addColorStop(){}};}};
class Element {
  constructor(){this.children=[];this.dataset={};this.attributes={};this.events={};this.offsetWidth=105;this.offsetHeight=43;this.style={setProperty(k,v){this[k]=v;}};this.classList={toggle(){}};}
  append(...children){this.children.push(...children);}
  replaceChildren(...children){this.children=children;}
  addEventListener(name,callback){this.events[name]=callback;}
  setAttribute(name,value){this.attributes[name]=value;}
}
const elements=Object.fromEntries(['poseLabels','poseLines','poseAxes','poseAnnotations','poseHeatScale','poseScaleMax','poseTorqueStatus','poseTorqueMetric'].map(id=>[id,new Element()]));
const translated=['metric','scale','axes','labels','orbit','magnitude','measured','residual','filtered'].map(key=>{const element=new Element();element.dataset.viewerI18n=key;return element;});
globalThis.document={getElementById:id=>elements[id],createElement:()=>new Element(),createElementNS:()=>new Element(),querySelectorAll:()=>translated};
const {LumosViewer,torqueVisual,labelColumns,clipProjectedLine}=await import(pathToFileURL(process.argv[2]));
assert.deepEqual(clipProjectedLine([-2,0,0,1],[2,0,0,1],720,500),[[0,250],[720,250]]);
assert.deepEqual(clipProjectedLine([0,0,-2,1],[0,0,0,1],720,500),[[360,250],[360,250]],'near-plane crossing retains the visible segment');
assert.equal(clipProjectedLine([0,0,-3,1],[0,0,-2,1],720,500),null);
assert.equal(clipProjectedLine([NaN,0,0,1],[0,0,0,1],720,500),null);
assert.deepEqual(torqueVisual(-2.5,true,5),{value:-2.5,ratio:.5,color:'#d69b35',level:'medium'});
assert.equal(torqueVisual(2.5,true,5).color,torqueVisual(-2.5,true,5).color);
assert.equal(torqueVisual(99,true,5).color,'#dc4d4d');
assert.equal(torqueVisual(0,true,5).color,'#3978f6');
for(const value of [undefined,null,NaN,Infinity])assert.equal(torqueVisual(value,true).value,null);
assert.equal(torqueVisual(2.5,false).value,null,'stale torque must never be shown as current');
for(const [width,height] of [[720,500],[360,440]]){
 const layout=labelColumns(width,height,86,40);assert.equal(layout.length,7);
 for(let i=0;i<7;i++){assert.equal(layout[i].left,i<3);assert(layout[i].x>=0&&layout[i].x+86<=width);assert(layout[i].y>=0&&layout[i].y+40<=height);}
 for(const indices of [[0,1,2],[3,4,5,6]])for(let i=1;i<indices.length;i++)assert(layout[indices[i]].y-layout[indices[i-1]].y>=40);
}
const canvas={style:{},dataset:{},width:720,height:500,clientWidth:720,clientHeight:500,addEventListener(){},dispatchEvent(){},getContext(type){return type==='2d'?context:null;}};
const zero=Array(6).fill(0),order=Array.from({length:6},(_,i)=>`j${i}`);
const model={root:'base',preview_q:zero,joint_order:order,gripper_width_m:.08,
 links:Array.from({length:8},(_,i)=>({name:i===0?'base':`link${i}`,visuals:[{geometry:{type:'box',size:[.04,.04,.04]},color:[.75,.75,.75,1]}]})),
 joints:Array.from({length:6},(_,i)=>({name:`j${i}`,type:'revolute',parent:i===0?'base':`link${i}`,child:`link${i+1}`,axis:[0,1,0],origin:{xyz:[0,0,.08],rpy:[0,0,0]}})).concat([{name:'finger',type:'prismatic',parent:'link6',child:'link7',axis:[0,1,0],origin:{xyz:[.1,0,0],rpy:[0,0,0]}}]),
 gripper_joints:[{name:'finger',closed:0,open:.04}]};
const viewer=new LumosViewer(canvas,model);await viewer.ready;
assert.equal(viewer.available,false,'actual CPU fallback is exercised');
const floor=viewer.scene.children.find(object=>object.material?.isShadowMaterial);
assert(floor,'WebGL floor receives shadows without an opaque grey surface');
assert.equal(floor.material.opacity,.12);assert.equal(floor.material.depthWrite,false);
const grid=viewer.scene.children.find(object=>object.isLineSegments&&object.type==='GridHelper');
assert(grid);assert.equal(grid.material.toneMapped,false);assert.equal(grid.material.opacity,1);
assert(gridStrokes.length>20,'CPU fallback actually draws visible grid lines');
const floorFreeFaces=viewer.cpuTriangles(720,500).length;
floor.visible=false;
assert.equal(viewer.cpuTriangles(720,500).length,floorFreeFaces,'scene floor must not cover the CPU grid');
floor.visible=true;
assert.equal(viewer.annotationElements.length,7);assert.equal(elements.poseLabels.children.length,7);
assert.equal(viewer.cpuLabels[0].parent,viewer.joints.get('j0').base,'line anchor is the actual joint origin');
assert.deepEqual(viewer.cpuLabels[0].position.toArray(),[0,0,0]);
const q=[.1,-.2,.3,-.4,.5,-.6];
viewer.update(q,.25,null,{live:true,sampleTime:1000,measuredNm:[-5,0,null,2.5,NaN,.5,-1],language:'en'});
const qBefore=order.map(name=>viewer.joints.get(name).motion.quaternion.toArray());
const materials=viewer.heatMeshes;
assert.equal(materials.find(item=>item.index===0).mesh.material.color.equals(materials.find(item=>item.index===0).baseColor),false);
assert.equal(materials.find(item=>item.index===2).mesh.material.color.equals(materials.find(item=>item.index===2).baseColor),true,'missing axis stays original grey');
assert.equal(materials.find(item=>item.index===-1).mesh.material.color.equals(materials.find(item=>item.index===-1).baseColor),true,'base is never assigned average torque');
assert.equal(viewer.annotationElements[0].value.textContent,'-5.00');assert.equal(viewer.annotationElements[2].value.textContent,'—');
assert(viewer.annotationElements[0].line.attributes.d.startsWith('M '));assert(!viewer.annotationElements[0].line.attributes.d.includes('NaN'));
assert.equal(translated[0].textContent,'Torque');
assert.equal(viewer.joints.get('finger').motion.position.y,.01,'TypeLJ opening mapping is unchanged');
const presentation={live:true,modelValid:true,measuredNm:[-5,0,1,2.5,0,.5,-1],currentMeasuredNm:[9,9,9,9,9,9,-.8],
 residualNm:[1.25,-.75,null,0,.4,-.2,-1],filteredResidualNm:[.2,-.1,null,0,.3,-.15,-.6],language:'en'};
viewer.update(q,.25,null,presentation);
const timelineBefore=JSON.stringify(viewer.poseTimeline.samples);
const selectMetric=value=>{elements.poseTorqueMetric.value=value;elements.poseTorqueMetric.events.change({target:{value}});};
selectMetric('residual');
assert.equal(viewer.annotationElements[0].value.textContent,'1.25','use the observer residual, never subtract mismatched current samples');
assert.equal(viewer.annotationElements[1].value.textContent,'-0.75','residual retains its sign');
assert.equal(viewer.annotationElements[2].value.textContent,'—','missing residual must not fall back to measured torque');
assert.equal(viewer.heatValues[0].ratio,.25);assert.equal(viewer.heatValues[6].value,-.8,'J7 uses its independent fresh motor torque');
assert(viewer.annotationElements[6].label.attributes.title.includes('no arm compensation'));
assert.equal(elements.poseTorqueStatus.textContent,'Lumos Residual torque · Nm');
selectMetric('filtered');
assert.equal(viewer.annotationElements[0].value.textContent,'0.20');assert.equal(viewer.heatValues[6].value,-.6,'filtered mode uses the existing observer filter');
assert.equal(elements.poseTorqueStatus.textContent,'Lumos Residual torque (filtered) · Nm');
assert.deepEqual(order.map(name=>viewer.joints.get(name).motion.quaternion.toArray()),qBefore,'metric selection cannot change any pose');
assert.equal(JSON.stringify(viewer.poseTimeline.samples),timelineBefore,'selection cannot create pose samples');
viewer.update(q,.25,null,{...presentation,modelValid:false});
assert(viewer.heatValues.every(value=>value.value===null),'invalid model must hide cached filtered residuals');
assert.equal(elements.poseTorqueStatus.textContent,'Model compensation unavailable');
selectMetric('residual');assert(viewer.heatValues.slice(0,6).every(value=>value.value===null));
assert.equal(viewer.heatValues[6].value,-.8,'gripper raw reading stays independent of the arm model');
selectMetric('measured');assert.equal(viewer.heatValues[0].value,-5,'model failure does not suppress real measured torque');
viewer.update(q,.25,null,{...presentation,filteredResidualNm:undefined});selectMetric('filtered');
assert(viewer.heatValues.every(value=>value.value===null),'missing filtered data must not be replaced with raw data');
assert.equal(elements.poseTorqueStatus.textContent,'No data');
viewer.update(q,.25,null,{...presentation,language:'zh'});
assert.equal(translated[8].textContent,'剩余力矩（滤后）');
assert.equal(elements.poseTorqueMetric.attributes['aria-label'],'力矩显示');
selectMetric('measured');
const colored=viewer.cpuTriangles(720,500).map(face=>face.color);
viewer.update(q,.25,null,{...presentation,live:false,language:'zh'});
assert.deepEqual(order.map(name=>viewer.joints.get(name).motion.quaternion.toArray()),qBefore,'freshness/heat changes cannot change pose coordinates');
for(const {mesh,baseColor} of materials)assert(mesh.material.color.equals(baseColor),'stale restores original mesh material');
assert.equal(viewer.annotationElements[0].value.textContent,'—');assert.equal(viewer.heatValues[0].value,null);
assert.equal(translated[0].textContent,'力矩');
assert.notDeepEqual(viewer.cpuTriangles(720,500).map(face=>face.color),colored,'CPU palette must refresh when measured torque becomes stale');
elements.poseAnnotations.events.change({target:{checked:false}});assert.equal(elements.poseLabels.hidden,true);assert.equal(elements.poseLines.hidden,true);
elements.poseAxes.events.change({target:{checked:true}});assert(viewer.axisHelpers.every(helper=>helper.visible));
elements.poseHeatScale.value='10';elements.poseHeatScale.events.change();assert.equal(viewer.heatScale,10);assert.equal(elements.poseScaleMax.textContent,'10 Nm');
assert.equal(viewer.heatValues[0].value,null,'scale changes cannot revive stale measurements');
for(const metric of ['residual','filtered','measured']){
 selectMetric(metric);assert(viewer.heatValues.every(value=>value.value===null),'switching metrics cannot revive stale readings, including J7');
}
console.log('TORQUE_PRESENTATION_OK');
""")
            result = subprocess.run(
                [shutil.which("node"), str(script), str(web / "viewer.js")],
                text=True, capture_output=True, timeout=30,
            )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("TORQUE_PRESENTATION_OK", result.stdout)
