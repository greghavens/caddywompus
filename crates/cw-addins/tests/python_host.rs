//! The Python host end to end: the embedded interpreter, the `cw` package built from the
//! class table, and programs run through the script manager.
//!
//! The interpreter is process-wide, so everything runs in one test, in order.

use std::cell::RefCell;
use std::collections::HashMap;
use std::path::Path;
use std::rc::Rc;

use cw_addins::api::Scripts;
use cw_addins::core_api::{HostSession, core_schema, install_session};
use cw_addins::dispatch::install_schema;
use cw_addins::enums::HostType;
use cw_addins::hosts::ModuleLoader;
use cw_addins::manager::{ScriptManager, SharedManager};
use cw_addins::manifest::ReaderSettings;
use cw_addins::paths::HostPaths;
use cw_addins::python::{self, PythonLayout, PythonLoader};
use pyo3::prelude::*;

fn write_program(root: &Path, name: &str, kind: &str, source: &str) -> std::path::PathBuf {
    let folder = root.join(name);
    std::fs::create_dir_all(&folder).unwrap();
    std::fs::write(folder.join(format!("{name}.py")), source).unwrap();
    std::fs::write(
        folder.join(format!("{name}.manifest")),
        format!(r#"{{"product": "Fusion", "type": "{kind}", "supportedOS": "windows|mac"}}"#),
    )
    .unwrap();
    folder
}

fn read_json(path: &Path) -> serde_json::Value {
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

#[test]
fn python_programs_run_against_the_class_table() {
    let dir = tempfile::tempdir().unwrap();
    let mut layout = PythonLayout::development(dir.path());
    layout.argv = vec!["caddywompus".to_owned(), "--flag".to_owned()];
    python::start(&layout).unwrap();
    assert_eq!(python::running_version(), python::PYTHON_VERSION);

    let paths = HostPaths::under(dir.path());
    let mut loaders: HashMap<HostType, Rc<dyn ModuleLoader>> = HashMap::new();
    loaders.insert(HostType::Python, Rc::new(PythonLoader));
    let manager: SharedManager = Rc::new(RefCell::new(ScriptManager::new(
        paths,
        ReaderSettings::default(),
        loaders,
    )));
    install_schema(core_schema());
    let session = HostSession::new(Rc::clone(&manager), "1.0.0");
    #[allow(clippy::arc_with_non_send_sync)]
    let document = std::sync::Arc::new(std::sync::Mutex::new(cw_design::Document::new(
        cw_design::Design::new_parametric(),
    )));
    *session.document.borrow_mut() = Some(document.clone());
    install_session(session);
    let console = manager.borrow().console().clone();
    python::native::set_report(Some(Rc::new(move |text: &str| console.write(text))));

    let out = dir.path().join("out.json");
    let out_text = out.to_string_lossy().replace('\\', "/");
    let programs = dir.path().join("linked");
    let probe = write_program(
        &programs,
        "Probe",
        "script",
        &format!(
            r#"
import json, sys, os
import cw, cw.core, cw.fusion, cw.cam,cw.sim
REC = {{}}
REC['name'] = __name__
REC['path'] = __path__
REC['in_modules'] = __name__ in sys.modules
REC['sys_path'] = list(sys.path)
REC['argv'] = list(sys.argv)
REC['ignore_environment'] = sys.flags.ignore_environment
REC['tcl'] = os.environ.get('TCL_LIBRARY')
REC['ssl'] = os.environ.get('SSL_CERT_FILE')
REC['stdout'] = type(sys.stdout).__name__
REC['auto_initial'] = cw.autoTerminate()
app = cw.core.Application.get()
design = cw.fusion.Design.cast(app.activeProduct)
width = design.userParameters.add('width',cw.core.ValueInput.createByString('5 mm'),'mm','part')
width.expression = '12 mm'
REC['design'] = [design.objectType, design.allComponents.count, design.rootComponent.bRepBodies.count,
                 design.timeline.markerPosition,design.allParameters.itemByName('width').value,design.userParameters.item(0).comment]
attrs = design.rootComponent.attributes
attribute = attrs.add('impact','sample','old')
attribute.value = 'new'
REC['attrs'] = [attrs.count, attrs.itemByName('impact','sample').value, design.findAttributes('impact','sample')[0].name, attribute.deleteMe(), attrs.count]
matrix = cw.core.Matrix3D.create()
matrix.translation = cw.core.Vector3D.create(1, 2, 3)
parent = design.rootComponent.occurrences.addNewComponent(matrix)
matrix.translation = cw.core.Vector3D.create(4, 5, 6)
child = parent.component.occurrences.addNewComponent(matrix)
proxy = parent.childOccurrences.item(0)
point = cw.core.Point3D.create()
point.transformBy(proxy.transform2)
REC['placement'] = [point.x, point.y, point.z, proxy.nativeObject.transform2.translation.x, design.rootComponent.allOccurrences.count]
manager = cw.fusion.TemporaryBRepManager.get()
bounds = cw.core.OrientedBoundingBox3D.create(cw.core.Point3D.create(),cw.core.Vector3D.create(1,0,0),cw.core.Vector3D.create(0,1,0),4,4,4)
block = manager.createBox(bounds)
bounds.length = 2
bounds.width = 2
bounds.height = 2
tool = manager.createBox(bounds)
manager.booleanOperation(block,tool,cw.fusion.BooleanTypes.DifferenceBooleanType)
moved = manager.copy(block)
manager.transform(moved,matrix)
REC['volume'] = [block.volume,tool.volume,moved.boundingBox.maxPoint.z,block.boundingBox.maxPoint.z]
probe=manager.copy(block)
bore=manager.createCylinderOrCone(cw.core.Point3D.create(1.5,0,-3),.25,cw.core.Point3D.create(1.5,0,3),.25)
assert manager.booleanOperation(probe,bore,cw.fusion.BooleanTypes.DifferenceBooleanType)
opts=cw.cam.RecognizedHolesInput.create()
assert opts.arePartialHolesFiltered
opts.arePartialHolesFiltered=False
assert not opts.filterPartialHoles
detected=cw.cam.RecognizedHole.recognizeHolesWithInput([probe,bore],opts)
assert detected.count==1
borehole=detected.item(0)
assert borehole.segmentCount==1 and borehole.isThrough and not borehole.hasErrors
assert abs(borehole.topDiameter-.5)<1e-7 and abs(borehole.totalLength-4)<1e-7
assert abs(borehole.top.x-1.5)<1e-7 and borehole.axis.z>.999 and abs(borehole.bottom.z+2)<1e-7
wall=borehole.segment(0)
assert wall.holeSegmentType==cw.cam.HoleSegmentType.HoleSegmentTypeCylinder
assert wall.faces[0].body==probe and wall.face==wall.faces[0]
assert len(borehole.getHoleSignatureXML())>30
groups=cw.cam.RecognizedHoleGroup.recognizeHoleGroups([probe,manager.copy(probe)])
assert groups.count==1 and groups.item(0).count==2 and not groups.item(0).hasErrors
root = design.rootComponent
sketch = root.sketches.add(root.xYConstructionPlane)
lines = sketch.sketchCurves.sketchLines
lines.addTwoPointRectangle(cw.core.Point3D.create(),cw.core.Point3D.create(2,3,0))
extrude = root.features.extrudeFeatures.addSimple(sketch.profiles.item(0),cw.core.ValueInput.createByReal(4),cw.fusion.FeatureOperations.NewBodyFeatureOperation)
REC['solid'] = [lines.count,sketch.profiles.count,extrude.bodies.count,extrude.bodies.item(0).volume]
cam = cw.cam.CAM.cast(app.activeDocument.products.itemByProductType("CAMProductType"))
assert cam and cam.productType=="CAMProductType" and cam.setups.count == 0
setupIn = cam.setups.createInput(cw.cam.OperationTypes.MillingOperation)
setupIn.name = "Stock"
setupIn.models = [extrude.bodies.item(0)]
assert len(setupIn.models)==1
setup = cam.setups.add(setupIn)
assert cam.setups.itemByName("Stock") == setup
operationIn = setup.operations.createInput("face")
operationIn.displayName = "Mill top"
cutter=cw.cam.Tool.createFromJson('{{"guid":"t1","type":"flat end mill","unit":"millimeters","geometry":{{"DC":8}},"start-values":{{"presets":[{{"guid":"a","name":"Aluminum","n":5000,"v_f":1000,"v_f_plunge":333}}]}}}}')
assert abs(cutter.parameters.itemByName("tool_diameter").value.value-.8)<1e-8
cutter.parameters.itemByName("tool_diameter").expression="6 mm"
extra=cutter.presets.add()
extra.name="Steel"
extra.id="b"
extra.parameters.itemByName("tool_spindleSpeed").expression="8200"
assert len(cutter.presets.itemsByName("St*"))==1
library=cw.cam.ToolLibrary.createEmpty()
assert library.add(cutter) and library.count==1
cutter=cw.cam.ToolLibrary.createFromJson(library.toJson()).item(0)
assert cutter.presets.count==2 and cutter.presets.item(1).name=="Steel"
assert library.remove(0) and library.count==0
operationIn.tool=cutter
assert operationIn.toolPreset.id=="a"
operationIn.toolPreset=cutter.presets.item(1)
assert operationIn.toolPreset.id=="b"
assert operationIn.parameters.itemByName("tool_spindleSpeed").value.value==8200
step = operationIn.parameters.itemByName("stepover")
step.expression = "3 mm"
assert abs(step.value.value-.3)<1e-9
job = setup.operations.add(operationIn)
assert job.strategy=="face" and cam.allOperations.count==1
result = cam.generateToolpath(job)
assert result.isGenerationCompleted and result.numberOfOperations==1 and job.isToolpathValid
assert job.toolPreset.id=="b"
shelf=cam.documentToolLibrary
assert shelf.count==1 and len(shelf.operationsByTool(job.tool))==1
assert len(shelf.toolsBySetupOrFolder(setup))==1
edited=shelf.item(0)
edited.presets.item(1).parameters.itemByName("tool_spindleSpeed").expression="6100"
assert shelf.update(edited,True)
assert not job.isToolpathValid
assert job.parameters.itemByName("tool_spindleSpeed").value.value==6100
assert cam.generateToolpath(job).isGenerationCompleted and job.isToolpathValid
programs=cam.ncPrograms
assert programs.count==0
proposal=programs.createInput()
proposal.displayName="First program"
proposal.operations=[setup]
proposal.parameters.itemByName("nc_program_orderByTool").expression="true"
nc=programs.add(proposal)
assert programs.item(0)==nc and programs.itemByName(nc.name)==nc
assert programs.itemByOperationId(nc.operationId)==nc
assert nc.parameters.itemByName("nc_program_orderByTool").value.value
assert nc.operations[0]==setup and len(nc.filteredOperations)==1
nc.operations=[job]
assert nc.operations[0]==job and proposal.operations[0]==setup
clock=cam.getMachiningTime([nc],1.,30000.,15.)
assert clock.feedDistance>0 and clock.rapidDistance>0
assert abs(clock.machiningTime-clock.totalFeedTime-clock.totalRapidTime-clock.totalToolChangeTime)<1e-8
assert cam.clearToolpath(setup) and not job.hasToolpath
assert len(nc.filteredOperations)==0
assert cam.generateToolpath(nc.operations).isGenerationCompleted
assert nc.filteredOperations[0]==job
assert cam.clearToolpath(job)
applied = job.parameters.itemByName("stepover")
assert abs(applied.value.value-0.3)<1e-9
step.value.value = 0.25
assert abs(applied.value.value-0.3)<1e-9
applied.value.value = 0.2
assert abs(job.parameters.itemByName("stepover").value.value-.2)<1e-9
assert cam.generateAllToolpaths(False).numberOfCompleted == 1 and job.hasToolpath
applied.expression="tool_diameter/4"
assert not job.isToolpathValid and abs(applied.value.value-.15)<1e-9
solid=extrude.bodies.item(0)
assert solid.faces.count==6 and solid.edges.count==12
roof=max(solid.faces,key=lambda f:f.boundingBox.minPoint.z)
assert roof.edges.count==4 and roof.body==solid
boundary=setup.operations.createInput("pocket2d")
path=cw.cam.CadContours2dParameterValue.cast(boundary.parameters.itemByName("contours").value)
work=path.getCurveSelections()
pick=work.createNewPocketSelection()
pick.inputGeometry=[roof]
assert work.count==1 and path.getCurveSelections().count==0
path.applyCurveSelections(work)
assert path.getCurveSelections().item(0).inputGeometry[0]==roof
work.clear()
assert not pick.isValid and path.getCurveSelections().count==1
rough=setup.operations.add(boundary)
assert cam.generateToolpath(rough).isGenerationCompleted and rough.isToolpathValid
profile=setup.operations.createInput("contour2d")
outline=profile.parameters.itemByName("contours").value
curves=outline.getCurveSelections()
chain=curves.createNewChainSelection()
chain.inputGeometry=[e for e in roof.edges]
assert len(chain.inputGeometry)==4
outline.applyCurveSelections(curves)
cut=setup.operations.add(profile)
assert cam.generateToolpath(cut).isGenerationCompleted and cut.isToolpathValid
curves.clear()
chain=curves.createNewChainSelection()
chain.inputGeometry=[lines.item(i) for i in (2,0,1,3)]
outline.applyCurveSelections(curves)
assert outline.getCurveSelections().item(0).inputGeometry[0]==lines.item(2)
lineCut=setup.operations.add(profile)
assert cam.generateToolpath(lineCut).isGenerationCompleted and lineCut.isToolpathValid
curves.clear()
whole=curves.createNewSketchSelection()
whole.inputGeometry=[sketch]
whole.loopType=cw.cam.LoopTypes.OnlyOutsideLoops
outline.applyCurveSelections(curves)
picked=outline.getCurveSelections().item(0).inputGeometry
assert len(picked)==1 and picked[0]==sketch
sketchCut=setup.operations.add(profile)
assert cam.generateToolpath(sketchCut).isGenerationCompleted and sketchCut.isToolpathValid
curves.clear()
shadow=curves.createNewSilhouetteSelection()
shadow.inputGeometry=[solid]
shadow.silhouetteTolerance=.0005
shadow.loopType=cw.cam.LoopTypes.OnlyOutsideLoops
outline.applyCurveSelections(curves)
saved=outline.getCurveSelections().item(0)
assert saved.inputGeometry[0]==solid and abs(saved.silhouetteTolerance-.0005)<1e-9
perimeter=setup.operations.add(profile)
assert cam.generateToolpath(perimeter).isGenerationCompleted and perimeter.isToolpathValid
shadow.inputGeometry=[]
shadow.isSetupModelSelected=True
outline.applyCurveSelections(curves)
auto=setup.operations.add(profile)
assert cam.generateToolpath(auto).isGenerationCompleted and auto.isToolpathValid
work.clear()
find=work.createNewPocketRecognitionSelection()
find.isSetupModelSelected=True
find.minimumPocketDepth=.1
find.maximumPocketDepth=1.
find.areHolesIncluded=True
find.minimumHoleDiameter=.3
path.applyCurveSelections(work)
rule=path.getCurveSelections().item(0)
assert rule.isSetupModelSelected and rule.areHolesIncluded and rule.minimumPocketDepth==.1 and rule.minimumHoleDiameter==.3
planes = root.constructionPlanes
pi = planes.createInput()
assert pi.setByOffset(root.xYConstructionPlane, cw.core.ValueInput.createByString('30 mm'))
offset = planes.add(pi)
assert planes.count == 1 and planes.item(0).name == offset.name
assert planes.item(1) is None
upper = root.sketches.add(offset)
upper.sketchCurves.sketchLines.addTwoPointRectangle(cw.core.Point3D.create(),cw.core.Point3D.create(2,3,0))
lofts = root.features.loftFeatures
spec = lofts.createInput(cw.fusion.FeatureOperations.NewBodyFeatureOperation)
sections = spec.loftSections
sections.add(sketch.profiles.item(0))
assert sections.count == 1 and sections.item(1) is None
sections.add(upper.profiles.item(0))
assert spec.loftSections.count == 2
assert sections.item(1).entity.parentSketch.name == upper.name
loft = lofts.add(spec)
loft.name = 'Through sections'
REC['loft'] = [lofts.count, lofts.item(0).name,loft.bodies.count,loft.bodies.item(0).volume]
rail = root.sketches.add(root.xZConstructionPlane)
railLines = rail.sketchCurves.sketchLines
seed = railLines.addByTwoPoints(cw.core.Point3D.create(0,0,0),cw.core.Point3D.create(0,-2,0))
railLines.addByTwoPoints(cw.core.Point3D.create(0,-4,0),cw.core.Point3D.create(0,-2,0))
path = root.features.createPath(seed)
assert path.count == 2 and path.item(0).entity.parentSketch.name == rail.name
assert root.features.createPath(seed, False).count == 1
newBody = cw.fusion.FeatureOperations.NewBodyFeatureOperation
pipes = root.features.pipeFeatures
pi = pipes.createInput(path, newBody)
pi.sectionType = cw.fusion.PipeSectionTypes.SquarePipeSectionType
pi.sectionSize = cw.core.ValueInput.createByString('20 mm')
pi.sectionThickness = cw.core.ValueInput.createByReal(0.25)
pi.distanceOne = cw.core.ValueInput.createByReal(0.5)
assert pi.isHollow and pi.distanceOne is not None
pipe = pipes.add(pi)
sweeps = root.features.sweepFeatures
si = sweeps.createInput(sketch.profiles.item(0), path, newBody)
si.taperAngle = cw.core.ValueInput.createByReal(0)
si.twistAngle = cw.core.ValueInput.createByString("0 deg")
sweep = sweeps.add(si)
REC['paths'] = [pipes.count, sweeps.count, pipe.bodies.item(0).volume, sweep.bodies.item(0).volume]
import math
bends = root.sketches.add(root.xYConstructionPlane)
c = bends.sketchCurves
pt = cw.core.Point3D.create
arc = c.sketchArcs.addByCenterStartSweep(pt(), pt(3,0,0), math.pi)
assert arc.objectType == cw.fusion.SketchArc.classType()
assert c.sketchArcs.count == 1 and c.sketchLines.count == 0
bendInput = pipes.createInput(root.features.createPath(arc),newBody)
bendInput.sectionSize = cw.core.ValueInput.createByReal(1)
bend = pipes.add(bendInput)
REC['bendVolume'] = bend.bodies.item(0).volume
other = c.sketchArcs.addByCenterStartEnd(pt(),pt(1,0,0),pt(0,1,0))
assert c.sketchArcs.count == 2 and other.deleteMe()
assert c.sketchArcs.count == 1
ellipse = c.sketchEllipses.add(pt(),pt(2,0,0),pt(0,1,0))
assert c.sketchEllipses.count == 1 and ellipse.deleteMe()
conic = c.sketchConicCurves.add(pt(),pt(2,0,0),pt(1,1,0),0.5)
assert c.sketchConicCurves.count == 1 and conic.deleteMe()
through = c.sketchArcs.addByThreePoints(pt(),pt(1,1,0),pt(2,0,0))
assert through.deleteMe()
diameter = c.sketchCircles.addByTwoPoints(pt(-1,0,0),pt(1,0,0))
circ = c.sketchCircles.addByThreePoints(pt(),pt(2,0,0),pt(1,1,0))
assert c.sketchCircles.count == 2 and diameter.deleteMe() and circ.deleteMe()
assert arc.startSketchPoint.geometry.x == 3
assert abs(arc.endSketchPoint.geometry.x + 3) < 1e-10
assert arc.centerSketchPoint.geometry.distanceTo(pt()) < 1e-10
assert bends.originPoint.isReference and bends.originPoint.isFixed
pts = bends.sketchPoints
joint = pts.add(pt(0,0,0))
oldCount = pts.count
edge = c.sketchLines.addByTwoPoints(joint,pt(0,3,0))
ring = c.sketchCircles.addByCenterRadius(edge.endSketchPoint,0.75)
assert pts.count == oldCount + 1
assert ring.centerSketchPoint.geometry.y == 3 and edge.startSketchPoint.geometry.x == 0
assert ring.deleteMe() and edge.deleteMe()
assert pts.count == oldCount + 1 and joint.isValid
l1 = c.sketchLines.addByTwoPoints(pt(),pt(2,0,0))
l2 = c.sketchLines.addByTwoPoints(pt(),pt(0,2,0))
corner = c.sketchArcs.addFillet(l1,pt(1,0,0),l2,pt(0,1,0),0.25)
assert corner.objectType == arc.objectType and c.sketchArcs.count == 2
assert root.features.createPath(l1).count == 3
solver = bends.geometricConstraints
assert solver.count == 2
h = c.sketchLines.addByTwoPoints(pt(5,1,0),pt(7,2,0))
horizontal = solver.addHorizontal(h)
assert horizontal.line.objectType == h.objectType and solver.count == 3
assert abs(h.endSketchPoint.geometry.y - h.startSketchPoint.geometry.y) < 1e-8
independent = pts.add(pt(5,3,0))
coincidence = solver.addCoincident(independent, h.startSketchPoint)
assert independent.geometry.distanceTo(h.startSketchPoint.geometry) < 1e-7
assert solver.count == 4 and solver.item(3).objectType == coincidence.objectType
assert h.deleteMe() and not horizontal.isValid
dims = bends.sketchDimensions
t1 = c.sketchLines.addByTwoPoints(pt(5,0,0),pt(8,4,0))
linear = dims.addDistanceDimension(t1.startSketchPoint,t1.endSketchPoint,cw.fusion.DimensionOrientations.AlignedDimensionOrientation,pt(8,5,0))
assert abs(linear.parameter.value - 5) < 1e-9 and linear.isDriving
linear.parameter.expression = '60 mm'
assert abs(t1.startSketchPoint.geometry.distanceTo(t1.endSketchPoint.geometry) - 6) < 1e-7
assert dims.item(0).parameter.name == linear.parameter.name
disk = c.sketchCircles.addByCenterRadius(pt(20,2,0),1.5)
diameter = dims.addDiameterDimension(disk,pt(22,3,0))
assert abs(diameter.parameter.value - 3) < 1e-10 and diameter.textPosition.y == 3
diameter.parameter.expression = '4 cm'
assert dims.count == 2 and abs(diameter.parameter.value - 4) < 1e-9
spin = root.sketches.add(root.xYConstructionPlane)
sc = spin.sketchCurves.sketchLines
sc.addTwoPointRectangle(pt(1,0,0),pt(2,3,0))
turns = root.features.revolveFeatures
section = spin.profiles.item(0)
rev = turns.createInput(section, root.yConstructionAxis, newBody)
assert rev.axis == root.yConstructionAxis and rev.profile.parentSketch == spin
assert rev.setAngleExtent(False,cw.core.ValueInput.createByReal(2 * math.pi))
cylinder = turns.add(rev)
assert cylinder.operation == newBody and turns.count == 1
assert abs(cylinder.bodies.item(0).volume - 9 * math.pi) < 1e-6
axisLine = sc.addByTwoPoints(pt(-1,-3,0),pt(-1,4,0))
rev = turns.createInput(section,axisLine,newBody)
assert rev.setTwoSideAngleExtent(cw.core.ValueInput.createByString("30 deg"),cw.core.ValueInput.createByString("60 deg"))
quarter = turns.add(rev)
quarter.name="Turn"
assert turns.item(1).name=="Turn" and abs(quarter.bodies.item(0).volume - 3.75 * math.pi) < 1e-6
plate = root.sketches.add(root.xYConstructionPlane)
plate.sketchCurves.sketchLines.addTwoPointRectangle(pt(30,0,0),pt(36,4,0))
stock = root.features.extrudeFeatures.addSimple(plate.profiles.item(0),cw.core.ValueInput.createByReal(5),newBody)
centers = cw.core.ObjectCollection.create()
centers.add(plate.sketchPoints.add(pt(32,2,0)))
centers.add(plate.sketchPoints.add(pt(34,2,0)))
holes = root.features.holeFeatures
cut = holes.createCounterboreInput(cw.core.ValueInput.createByString('10 mm'),
    cw.core.ValueInput.createByReal(1.6),cw.core.ValueInput.createByReal(1))
assert cut.setPositionBySketchPoints(centers)
assert cut.setAllExtent(1) and not cut.isDefaultDirection
group = holes.add(cut)
assert group.holeDepth is None and abs(group.holeDiameter.value-1)<1e-8
assert abs(group.counterboreDepth.value - 1) < 1e-9 and abs(group.counterboreDiameter.value - 1.6) < 1e-9
group.holeDiameter.expression = '12 mm'
assert abs(stock.bodies.item(0).volume - (120 - 4.16 * math.pi)) < 1e-6
assert group.holeType == cw.fusion.HoleTypes.CounterboreHoleType
plain = holes.createSimpleInput(cw.core.ValueInput.createByReal(1))
assert plain.holeType == cw.fusion.HoleTypes.SimpleHoleType
single = holes.createCountersinkInput(cw.core.ValueInput.createByReal(1),
    cw.core.ValueInput.createByReal(1.4),cw.core.ValueInput.createByString('90 deg'))
location = cw.core.ObjectCollection.create()
location.add(plate.sketchPoints.add(pt(33,1,0)))
assert single.setPositionBySketchPoints(location)
single.isDefaultDirection = False
single.tipAngle=cw.core.ValueInput.createByString('90 deg')
assert single.setDistanceExtent(cw.core.ValueInput.createByString('2 cm'))
try:
    holes.add(single)
except RuntimeError:
    pass
else:
    raise AssertionError('a seat intersecting another opening was committed')
assert holes.count == 1
location = cw.core.ObjectCollection.create()
location.add(plate.sketchPoints.add(pt(33,0.8,0)))
assert single.setPositionBySketchPoints(location)
drill = holes.add(single)
assert drill.holeType == cw.fusion.HoleTypes.CountersinkHoleType
assert abs(drill.countersinkAngle.value - math.pi/2) < 1e-7
assert holes.count == 2 and abs(drill.holeDepth.value-2)<1e-8
assert abs(stock.bodies.item(0).volume - (120 - (4.16+0.25*(2+1/6)+0.2*0.34/3)*math.pi)) < 1e-6
parent.activate()
inside = parent.component
drawing = inside.sketches.add(inside.xYConstructionPlane)
circle = drawing.sketchCurves.sketchCircles.addByCenterRadius(cw.core.Point3D.create(),1)
circle.isConstruction = True
REC['inside'] = [design.activeOccurrence.isActive, inside.sketches.count, root.sketches.count, drawing.profiles.count]
circle.isConstruction = False
REC['inside'].append(drawing.profiles.count)
create=inside.features.extrudeFeatures
part=create.addSimple(drawing.profiles.item(0),cw.core.ValueInput.createByReal(2),newBody).bodies.item(0)
drill=inside.sketches.add(inside.xYConstructionPlane)
drill.sketchCurves.sketchCircles.addByCenterRadius(cw.core.Point3D.create(),0.5)
tool=create.addSimple(drill.profiles.item(0),cw.core.ValueInput.createByReal(3),newBody).bodies.item(0)
items=cw.core.ObjectCollection.create()
items.add(tool)
combines=inside.features.combineFeatures
assert combines.count==0
request=combines.createInput(part,items)
assert request.targetBody==part and request.toolBodies.item(0)==tool
request.operation=cw.fusion.FeatureOperations.CutFeatureOperation
request.isKeepToolBodies=True
cut=combines.add(request)
assert cut.targetBody==part and cut.toolBodies.item(0)==tool and cut.bodies.item(0)==part
assert cut.operation==request.operation and cut.isKeepToolBodies
assert abs(part.volume-1.5*math.pi)<1e-5
cut.name="Bore"
assert combines.count==1 and combines.item(0)==cut and combines.itemByName("Bore")==cut
cut.isKeepToolBodies=False
assert inside.bRepBodies.count==1 and not tool.isValid and not request.isValid
assert cut.bodies.count==1 and abs(cut.bodies.item(0).volume-1.5*math.pi)<1e-5
cut.operation=cw.fusion.FeatureOperations.IntersectFeatureOperation
assert abs(part.volume-0.5*math.pi)<1e-5
cut.isKeepToolBodies=True
assert inside.bRepBodies.count==2 and tool.isValid
splits = inside.features.splitBodyFeatures
pi = inside.constructionPlanes.createInput()
assert pi.setByOffset(inside.xYConstructionPlane, cw.core.ValueInput.createByString("10 mm"))
divider = inside.constructionPlanes.add(pi)
spec = splits.createInput(tool, inside.xYConstructionPlane, False)
assert spec.splitBodies == tool and not spec.isSplittingToolExtended
spec.splitBodies = part
spec.splittingTool = divider
spec.isSplittingToolExtended = True
assert spec.splitBodies == part and spec.splittingTool == divider
split = splits.add(spec)
split.name = "Halves"
assert splits.itemByName("Halves") == split and split.isSplittingToolExtended
assert split.splittingTool == divider and split.splitBodies.item(0) == part
assert split.bodies.count == 2 and split.bodies.item(0) == part
assert inside.bRepBodies.count == 3 and tool.isValid
assert all(abs(split.bodies.item(i).volume - 0.25 * math.pi) < 1.e-6 for i in range(2))
moves=inside.features.moveFeatures
moving=cw.core.ObjectCollection.create()
moving.add(tool)
vi=cw.core.ValueInput.createByReal
ms=moves.createInput2(moving)
assert ms.inputEntities.item(0)==tool
assert ms.defineAsTranslateXYZ(vi(2),vi(0),vi(0),True)
moved=moves.add(ms)
assert moved.inputEntities.item(0)==tool and moved.bodies.item(0)==tool
assert moved.definition.parentMoveFeature == moved and moved.definition.isDesignSpace
assert abs(moved.definition.xDistance.value-2)<1.e-7
moved.definition.xDistance.expression="40 mm"
assert abs(tool.boundingBox.minPoint.x-3.5)<1.e-6
assert ms.defineAsRotate(inside.zConstructionAxis,vi(0.5*math.pi))
turn=moves.add(ms)
assert abs(turn.definition.angle.value-0.5*math.pi)<1.e-7
assert abs(tool.boundingBox.minPoint.y-3.5)<1.e-6
assert ms.defineAsTranslateAlongEntity(inside.zConstructionAxis,vi(3))
slide=moves.add(ms)
assert abs(slide.definition.distance.value-3)<1.e-7
free=cw.core.Matrix3D.create()
free.translation=cw.core.Vector3D.create(0,-4,-3)
assert ms.defineAsFreeMove(free)
reset=moves.add(ms)
assert abs(reset.definition.transform.translation.y+4)<1.e-6
assert abs(tool.boundingBox.minPoint.y+0.5)<1.e-6 and abs(tool.boundingBox.minPoint.z)<1.e-6
assert moves.count == 4 and inside.bRepBodies.count==3
scales=inside.features.scaleFeatures
spec=scales.createInput(moving, drawing.originPoint,vi(2))
assert spec.isUniform and spec.inputEntities.item(0)==tool and spec.point==drawing.originPoint
uniform=scales.add(spec)
assert uniform.bodies.item(0)==tool and uniform.inputEntities.item(0)==tool
assert uniform.isUniform and abs(uniform.scaleFactor.value-2)<1e-6
assert uniform.point==drawing.originPoint and abs(tool.volume-6*math.pi)<1e-5
uniform.scaleFactor.expression="1"
assert abs(tool.volume-0.75*math.pi)<1e-6
assert spec.setToNonUniform(vi(2),vi(3),vi(4))
assert not spec.isUniform and abs(spec.zScale.realValue-4)<1e-6
axes=scales.add(spec)
assert not axes.isUniform and axes.scaleFactor is None
assert abs(axes.yScale.value-3)<1e-6 and abs(tool.boundingBox.maxPoint.z-12)<1e-6
assert abs(tool.volume-18*math.pi)<1e-5
for par in (axes.xScale,axes.yScale,axes.zScale):
    par.expression="1"
assert scales.count==2 and abs(tool.volume-0.75*math.pi)<1e-6
assert ms.defineAsTranslateXYZ(vi(4),vi(0),vi(0),True)
moves.add(ms)
radial=inside.features.circularPatternFeatures
cir=radial.createInput(moving,inside.zConstructionAxis)
cir.quantity=vi(4)
cir.totalAngle=cw.core.ValueInput.createByString('360 deg')
ring=radial.add(cir)
assert ring.axis==inside.zConstructionAxis
assert ring.bodies.count==3 and ring.inputEntities.item(0)==tool
assert abs(ring.totalAngle.value-2*math.pi)<1e-6 and ring.quantity.value==4
assert ring.patternElements.count==4 and ring.patternElements.item(0).id==0
last=ring.bodies.item(2)
assert abs(last.boundingBox.minPoint.y+4.5)<1e-6
ring.patternElements.item(1).isSuppressed=True
assert ring.bodies.count==2 and ring.bodies.item(1)==last
assert list(ring.suppressedElementsIds)==[1] and ring.patternElements.item(1).isSuppressed
ring.suppressedElementsIds=[1,2,3]
assert ring.bodies.count==0
patterns=inside.features.rectangularPatternFeatures
req=patterns.createInput(moving,inside.xConstructionAxis,vi(3),vi(5),cw.fusion.PatternDistanceType.SpacingPatternDistanceType)
assert req.setDirectionTwo(inside.zConstructionAxis,vi(2),vi(4))
req.isSymmetricInDirectionOne=True
grid=patterns.add(req)
assert grid.directionOneEntity==inside.xConstructionAxis and grid.directionTwoEntity==inside.zConstructionAxis
assert grid.bodies.count==5 and grid.quantityOne.value==3 and grid.quantityTwo.value==2
assert abs(grid.distanceOne.value-5)<1e-6 and grid.isSymmetricInDirectionOne
assert grid.patternElements.count==6
assert abs(grid.patternElements.item(1).transform.translation.x+5)<1e-6
assert abs(grid.bodies.item(4).boundingBox.maxPoint.z-7)<1e-6
grid.suppressedElementsIds=[1,2,3,4,5]
assert grid.bodies.count==0
mirrors=inside.features.mirrorFeatures
flip=mirrors.createInput(moving,inside.yZConstructionPlane)
reflected=mirrors.add(flip)
assert reflected.mirrorPlane==inside.yZConstructionPlane
assert mirrors.count==1 and reflected.bodies.count==1 and not reflected.isCombine
assert abs(reflected.bodies.item(0).boundingBox.minPoint.x+4.5)<1e-6
panel=inside.sketches.add(inside.xYConstructionPlane)
P=cw.core.Point3D.create
panel.sketchCurves.sketchLines.addTwoPointRectangle(P(10,0,0),P(14,4,0))
cube=create.addSimple(panel.profiles.item(0),vi(4),newBody).bodies.item(0)
panels=cw.core.ObjectCollection.create()
assert panels.add(cube.faces.item(0))
shells=inside.features.shellFeatures
shellIn=shells.createInput(panels,False)
shellIn.insideThickness=vi(0.5)
assert shellIn.inputEntities.item(0)==cube.faces.item(0) and not shellIn.isTangentChain
skin=shells.add(shellIn)
assert skin.bodies.item(0)==cube and skin.insideThickness.value==0.5
assert abs(cube.volume-32.5)<1e-5
skin.insideThickness.expression="1 cm"
assert abs(cube.volume-52)<1e-5 and abs(skin.outsideThickness.value)<1e-6
for bevel in (True, False):
    profile=inside.sketches.add(inside.xYConstructionPlane)
    pos=21 if bevel else 31
    profile.sketchCurves.sketchLines.addTwoPointRectangle(P(pos,0,0),P(pos+4,4,0))
    blank=create.addSimple(profile.profiles.item(0),vi(4),newBody).bodies.item(0)
    edges=cw.core.ObjectCollection.create()
    assert edges.add(blank.edges.item(0))
    if bevel:
        col=inside.features.chamferFeatures
        data=col.createInput2()
        edgeSets=data.chamferEdgeSets
        group=edgeSets.addEqualDistanceChamferEdgeSet(edges,vi(0.5),False)
    else:
        col=inside.features.filletFeatures
        data=col.createInput()
        edgeSets=data.edgeSetInputs
        group=edgeSets.addConstantRadiusEdgeSet(edges,vi(0.3),False)
        group.radius=vi(0.5)
        assert abs(group.radius.realValue-0.5)<1e-6 and group.entities.item(0)==blank.edges.item(0)
    assert edgeSets.count==1 and group==edgeSets.item(0)
    cutback=col.add(data)
    assert col.count==1 and col.item(0)==cutback and cutback.bodies.item(0)==blank
    assert cutback.edgeSets.count==1 and not cutback.edgeSets.item(0).isTangentChain
    size=cutback.edgeSets.item(0).distance if bevel else cutback.edgeSets.item(0).radius
    assert abs(size.value-0.5)<1e-6
    reduction=0.5 if bevel else 1-math.pi/4
    assert abs(blank.volume-(64-reduction))<1e-5, (bevel,blank.volume,64-reduction,size.expression)
    size.expression="1 cm"
    assert abs(blank.volume-(64-4*reduction))<1e-5, (bevel,blank.volume,64-4*reduction,size.expression)
    assert abs(cube.volume-52)<1e-5
forms=inside.features.formFeatures
form=forms.add()
assert form.startEdit()
cages=form.tSplineBodies
V=cw.core.Vector3D.create
shape=cages.createBoxInput(P(0,0,0),V(1,0,0),V(0,1,0),2.,3.,4.)
shape.xFaceCount=1
shape.yFaceCount=1
shape.zFaceCount=1
net=cages.addByShapeInput(shape)
net.name="Block"
assert forms.item(0)==form and cages.itemByName("Block")==net
assert net.parentFormFeature==form and net.getTSMDescription()
assert net.faces.count==6 and net.edges.count==12 and net.vertices.count==8
face=net.faces.item(0)
assert face.sideCount==face.edges.count==face.vertices.count==4
edge=face.edges.item(0)
assert edge.parentBody==net and edge.faces.count==2
corner=edge.startVertex
assert corner.edges.count==corner.faces.count==3 and corner!=edge.endVertex
assert corner.grips.count>0 and corner.grips.item(0).parentVertex==corner
x=corner.geometry.x
assert corner.move(V(1,0,0)) and abs(corner.geometry.x-x-1)<1e-6
assert corner.move(V(-1,0,0))
for i in range(net.edges.count):
    net.edges.item(i).isCreased=True
assert edge.isCreased
manager=form.tSplineManager
assert manager.parent==form and manager.hasConsistentOrientation([face])
matrix=cw.core.Matrix3D.create()
matrix.translation=V(0,0,1)
op=cw.fusion.EditFormInput.create([corner],matrix)
assert op.entities[0]==corner and not op.isExtrude and not op.isSoftModification
assert op.setSoftModificationDistance(0.5) and op.isSoftModification
op.isSoftModification=False
z=corner.geometry.z
assert manager.editForm(op) and abs(corner.geometry.z-z-1)<1e-6
matrix.translation=V(0,0,-1)
op.transform=matrix
assert manager.editForm(op) and abs(corner.geometry.z-z)<1e-6
assert form.finishEdit()
assert net.bRepBody==form.bodies.item(0) and abs(net.bRepBody.volume-24)<1e-6
assert form.startEdit()
assert net.move(V(2,0,0)) and form.finishEdit()
scratch=forms.add()
assert scratch.startEdit()
m=scratch.tSplineManager
corners=[P(0,0,0),P(2,0,0),P(2,2,0),P(0,2,0)]
fc=m.addFace(cw.fusion.FormAddFaceInput.create(corners))
assert fc.sideCount==4 and fc.parentBody==scratch.tSplineBodies.item(0)
q=cw.fusion.FormSubdivideInput.create([fc],2,2)
assert q.widthFaceCount==2 and q.faces[0]==fc
q.lengthFaceCount=3
assert m.subdivide(q)
assert scratch.tSplineBodies.item(0).faces.count==6
patch=m.addFace(cw.fusion.FormAddFaceInput.create([P(4,0,0),P(6,0,0),P(6,2,0),P(4,2,0)]))
assert patch.parentBody!=fc.parentBody
point=cw.fusion.FormInsertPointInput.create()
point.insertionMode=cw.fusion.FormInsertionModes.SimpleFormInsertionMode
assert point.addEdgePointAtFraction(patch.edges.item(0),0.5)
assert point.addEdgePointAtFraction(patch.edges.item(2),0.5)
made=m.insertPoint(point)
assert len(made)==2 and made[0].parentBody==patch.parentBody
assert made[0].parentBody.faces.count==2
assert scratch.finishEdit()
assert abs(corner.geometry.x-x-2)<1e-6
design.activateRootComponent()
sim=cw.sim.Simulations.get(app.activeDocument)
assert sim==cw.sim.Simulations.get(app.activeDocument)
units=sim.simulationUnitsManager
assert units.getForceUnitString(cw.sim.ForceUnits.NewtonForceUnit)=="N"
assert abs(units.evaluateExpression("1 in + 10 mm","cm")-3.54)<1e-8
assert not units.isValidExpression("1 kg + 5 s","N")
draft=sim.simulationDefaultUnits
draft.forceUnit=cw.sim.ForceUnits.PoundForceUnit
assert units.getForceUnitString(0)=="N"
sim.simulationDefaultUnits=draft
assert units.getForceUnitString(0)=="lbforce"
models=sim.simulationModels
assert models.count>0 and sim.studies.count==0
thermal=models.item(0).studies.add(cw.sim.StudyTypes.ThermalStudyType,"Heat transfer")
assert thermal.activate() and thermal.isActive and sim.studies.itemByName("Heat transfer")==thermal
assert thermal.loadCases.count==1
assert thermal.deleteMe() and not thermal.isValid and sim.studies.count==0
REC['app_repr'] = repr(app)
REC['object_type'] = app.objectType
REC['class_type'] = cw.core.ObjectCollection.classType()
def err(fn):
    try:
        return ['ok', repr(fn())]
    except Exception as e:
        return [type(e).__name__, str(e)]
REC['ctor'] = err(lambda: cw.core.ObjectCollection())
REC['auto_int'] = err(lambda: cw.autoTerminate(0))
oc = cw.core.ObjectCollection.create()
REC['add'] = oc.add(app)
REC['add2'] = oc.add(app)
REC['len'] = len(oc)
REC['neg5'] = err(lambda: oc[-5])
REC['item10'] = repr(oc.item(10))
REC['find'] = oc.find(app, 1)
REC['as_array'] = type(oc.asArray()).__name__
REC['with_vector'] = err(lambda: cw.core.ObjectCollection.createWithArray(oc.asArray()))
REC['cast'] = [repr(cw.core.Base.cast(app)), repr(cw.core.Scripts.cast(app))]
REC['eq'] = [app == cw.core.Application.get(), cw.core.Base.__eq__(app, oc)]
REC['bad_index'] = err(lambda: app.scripts.item(99))
REC['last_error'] = app.getLastError()
REC['scripts_by_name'] = type(app.scripts.itemsByName('Probe')).__name__
REC['register_empty'] = err(lambda: app.registerCustomEvent(''))
REC['enum'] = cw.core.ProgrammingLanguages.TypeScriptProgrammingLanguage
ev = app.registerCustomEvent('probeEvent')
got = []
class H(cw.core.CustomEventHandler):
    def __init__(self):
        super().__init__()
    def notify(self, args):
        got.append([args.additionalInfo, args.firingEvent.eventId, cw.autoTerminate()])
h = H()
REC['add_handler'] = ev.add(h)
REC['annotation'] = ev.add.__annotations__['handler']
REC['fire'] = app.fireCustomEvent('probeEvent', 'payload')
dropped = H()
ev.add(dropped)
del dropped
cw.autoTerminate(False)
cw.doEvents()
REC['notified'] = list(got)
print('printed by the probe')

def run(context):
    REC['context'] = context
    with open('{out_text}', 'w') as f:
        json.dump(REC, f)

def stop(context):
    REC['stop_context'] = context
    with open('{out_text}', 'w') as f:
        json.dump(REC, f)
"#
        ),
    );
    let script = Scripts::new(Rc::clone(&manager))
        .add_existing(Some(&probe.to_string_lossy()))
        .unwrap();
    assert!(script.run(true).unwrap());
    assert!(out.exists(), "{:?}", manager.borrow().console().lines());
    let rec = read_json(&out);
    assert_eq!(
        rec["attrs"],
        serde_json::json!([1, "new", "sample", true, 0])
    );
    assert_eq!(rec["inside"], serde_json::json!([true, 1, 6, 0, 1]));
    assert_eq!(rec["loft"][0], 1);
    assert_eq!(rec["loft"][1], "Through sections");
    assert_eq!(rec["loft"][2], 1);
    assert!((rec["loft"][3].as_f64().unwrap() - 18.).abs() < 1e-6);
    assert!(
        (rec["bendVolume"].as_f64().unwrap() - 0.75 * std::f64::consts::PI.powi(2)).abs() < 1e-6
    );
    let values: [f64; 4] = serde_json::from_value(rec["paths"].clone()).unwrap();
    assert_eq!(&values[..2], &[1., 1.]);
    assert!((values[2] - 3.5).abs() < 1e-6);
    assert!((values[3] - 24.).abs() < 1e-6);
    let solid: [f64; 4] = serde_json::from_value(rec["solid"].clone()).unwrap();
    assert_eq!(&solid[..3], &[4., 1., 1.]);
    assert!((solid[3] - 24.).abs() < 1e-6);
    let measured: [f64; 4] = serde_json::from_value(rec["volume"].clone()).unwrap();
    for (v, want) in measured.into_iter().zip([56., 8., 8., 2.]) {
        assert!((v - want).abs() < 1e-6, "{measured:?}");
    }
    let coords: Vec<f64> = serde_json::from_value(rec["placement"].clone()).unwrap();
    assert_eq!(coords, [5., 7., 9., 4., 2.]);
    let mut values = rec["design"].as_array().unwrap().clone();
    assert!((values.remove(4).as_f64().unwrap() - 1.2).abs() < 1e-12);
    assert_eq!(
        serde_json::Value::Array(values),
        serde_json::json!(["cw::fusion::Design", 1, 0, 0, "part"])
    );
    {
        let guard = document.lock().unwrap();
        let d = guard.design();
        let bytes = cw_design::document::export_f3d_bytes(d).unwrap();
        let loaded = cw_design::document::import_f3d_bytes(&bytes).unwrap();
        let bodies = loaded.solid_bodies();
        assert_eq!(bodies.len(), 18);
        assert!((bodies[15].volume(1e-7).unwrap() - 24.).abs() < 1e-5);
        assert!((bodies[13].volume(1e-7).unwrap() - 62.).abs() < 1e-5);
        assert!((bodies[14].volume(1e-7).unwrap() - 60. - std::f64::consts::PI).abs() < 1e-5);
        assert!((bodies[12].volume(1e-7).unwrap() - 52.).abs() < 1e-5);
        assert!((bodies[11].volume(1e-6).unwrap() - 0.75 * std::f64::consts::PI).abs() < 1e-6);
        assert!((bodies[8].volume(1e-6).unwrap() - 0.25 * std::f64::consts::PI).abs() < 1e-6);
        assert!((bodies[9].volume(1e-6).unwrap() - 0.25 * std::f64::consts::PI).abs() < 1e-6);
        assert!((bodies[10].volume(1e-6).unwrap() - 0.75 * std::f64::consts::PI).abs() < 1e-6);
        assert!(
            (bodies[7].volume(1e-7).unwrap()
                - (120. - (4.16 + 0.25 * (2. + 1. / 6.) + 0.2 * 0.34 / 3.) * std::f64::consts::PI))
                .abs()
                < 1e-6
        );
        assert!((bodies[5].volume(1e-6).unwrap() - 9. * std::f64::consts::PI).abs() < 1e-6);
        assert!((bodies[6].volume(1e-6).unwrap() - 3.75 * std::f64::consts::PI).abs() < 1e-6);
        assert!(
            (bodies[4].volume(1e-6).unwrap() - 0.75 * std::f64::consts::PI.powi(2)).abs() < 1e-6
        );
        assert!((bodies[2].volume(1e-6).unwrap() - 3.5).abs() < 1e-6);
        assert!((bodies[3].volume(1e-6).unwrap() - 24.).abs() < 1e-6);
        assert!((bodies[1].volume(1e-6).unwrap() - 18.).abs() < 1e-6);
        assert!((bodies[0].volume(1e-6).unwrap() - 24.).abs() < 1e-6);
        let param = d.user_parameter_by_name(Some("width")).unwrap().unwrap();
        assert!((d.parameter_value(param).unwrap() - 1.2).abs() < 1.0e-9);
    }

    let entry = probe.join("Probe.py");
    assert_eq!(
        rec["name"],
        cw_addins::hosts::sandbox_module_name(&entry.to_string_lossy())
    );
    assert_eq!(rec["path"][0], probe.to_string_lossy().as_ref());
    assert_eq!(rec["in_modules"], true);
    let sys_path: Vec<String> = serde_json::from_value(rec["sys_path"].clone()).unwrap();
    let expected: Vec<String> = layout
        .search_path()
        .iter()
        .chain(layout.appended_paths().iter())
        .map(|path| path.to_string_lossy().into_owned())
        .collect();
    // The four configured entries come first, in order (after the folder `sys.argv`
    // names, when it names one); the three appended ones come last.
    let start = sys_path
        .iter()
        .position(|entry| *entry == expected[0])
        .expect("the standard library is on the path");
    assert_eq!(sys_path[start..start + 4], expected[..4], "{sys_path:?}");
    assert!(sys_path.ends_with(&expected[4..]), "{sys_path:?}");
    assert_eq!(rec["argv"], serde_json::json!(["caddywompus", "--flag"]));
    assert_eq!(rec["ignore_environment"], 1);
    assert_eq!(rec["stdout"], "StdOutputRedirect");
    assert_eq!(rec["auto_initial"], true);
    assert_eq!(rec["app_repr"], "<class 'cw.core.Application'>");
    assert_eq!(rec["object_type"], "cw::core::Application");
    assert_eq!(rec["class_type"], "cw::core::ObjectCollection");
    assert_eq!(
        rec["ctor"],
        serde_json::json!(["AttributeError", "No constructor defined"])
    );
    assert_eq!(rec["auto_int"][0], "TypeError");
    assert_eq!(rec["add"], true);
    assert_eq!(rec["add2"], true);
    assert_eq!(rec["len"], 2);
    assert_eq!(
        rec["neg5"],
        serde_json::json!(["IndexError", "The index (-3) is out of range."])
    );
    assert_eq!(rec["item10"], "None");
    assert_eq!(rec["find"], 1);
    assert_eq!(rec["as_array"], "BaseVector");
    assert_eq!(rec["with_vector"][0], "TypeError");
    assert_eq!(
        rec["cast"],
        serde_json::json!(["<class 'cw.core.Application'>", "None"])
    );
    assert_eq!(rec["eq"], serde_json::json!([true, false]));
    assert_eq!(rec["bad_index"][0], "RuntimeError");
    assert!(rec["bad_index"][1].as_str().unwrap().starts_with("3 : "));
    assert_eq!(rec["last_error"][0], 3);
    assert_eq!(rec["scripts_by_name"], "ScriptVector");
    assert_eq!(rec["register_empty"][0], "RuntimeError");
    assert_eq!(rec["enum"], 3);
    assert_eq!(rec["add_handler"], true);
    assert_eq!(rec["annotation"], "CustomEventHandler");
    assert_eq!(rec["fire"], false);
    assert_eq!(
        rec["notified"],
        serde_json::json!([["payload", "probeEvent", false]])
    );
    assert_eq!(
        rec["context"],
        serde_json::json!({"IsApplicationStartup": false})
    );
    assert!(
        manager
            .borrow()
            .console()
            .lines()
            .iter()
            .any(|line| line == "printed by the probe")
    );
    // A script that turned auto-terminate off keeps running until stopped.
    assert!(script.is_running().unwrap());
    assert!(script.stop().unwrap());
    let rec = read_json(&out);
    assert_eq!(
        rec["stop_context"],
        serde_json::json!({"IsApplicationClosing": false})
    );
    let name = cw_addins::hosts::sandbox_module_name(&entry.to_string_lossy());
    let still_loaded = pyo3::Python::attach(|py| {
        py.import("sys")
            .unwrap()
            .getattr("modules")
            .unwrap()
            .contains(name.as_str())
            .unwrap()
    });
    assert!(!still_loaded);
    #[allow(clippy::arc_with_non_send_sync)]
    let direct_doc = std::sync::Arc::new(std::sync::Mutex::new(cw_design::Document::new(
        cw_design::Design::new_direct(),
    )));
    let session = HostSession::new(Rc::clone(&manager), "1.0.0");
    *session.document.borrow_mut() = Some(direct_doc.clone());
    install_session(session);
    let free = write_program(
        &programs,
        "ControlCages",
        "script",
        r#"
import cw.core,cw.fusion
def run(context):
    design=cw.fusion.Design.cast(cw.core.Application.get().activeProduct)
    comp=design.rootComponent
    manager=comp.tSplineManager
    assert manager.parent==comp
    pool=comp.tSplineBodies
    assert pool.count==0
    P=cw.core.Point3D.create
    V=cw.core.Vector3D.create
    q=pool.createPlaneInput(P(0,0,0),V(1,0,0),V(0,1,0),2.,3.)
    q.xFaceCount=q.yFaceCount=1
    net=pool.addByShapeInput(q)
    assert net.parentFormFeature is None and comp.bRepBodies.count==1
    assert net.bRepBody==comp.bRepBodies.item(0)
    assert manager.subdivide(cw.fusion.FormSubdivideInput.create([net.faces.item(0)],2,2))
    assert net.faces.count==4 and abs(net.bRepBody.area-6)<1e-5
    net.name="Plate"
"#,
    );
    let free = Scripts::new(Rc::clone(&manager))
        .add_existing(Some(&free.to_string_lossy()))
        .unwrap();
    free.run(true).unwrap();
    let guard = direct_doc.lock().unwrap();
    let design = guard.design();
    let cages = design.component_forms(design.root_component_key()).unwrap();
    assert_eq!(cages.count(), 1, "{:?}", manager.borrow().console().lines());
    assert_eq!(
        cages.bodies()[0].name(),
        "Plate",
        "{:?}",
        manager.borrow().console().lines()
    );
    drop(guard);
    let session = HostSession::new(Rc::clone(&manager), "1.0.0");
    *session.document.borrow_mut() = Some(document.clone());
    install_session(session);

    // A raising run is reported with its traceback and the program does not run.
    let failing = write_program(
        &programs,
        "Failing",
        "addin",
        "def run(context):\n    raise ValueError('broken')\n",
    );
    let failing = Scripts::new(Rc::clone(&manager))
        .add_existing(Some(&failing.to_string_lossy()))
        .unwrap();
    failing.run(true).unwrap();
    assert!(!failing.is_running().unwrap());
    let lines = manager.borrow().console().lines();
    assert!(
        lines
            .iter()
            .any(|line| line.contains("ValueError: broken") && line.contains("Traceback")),
        "{lines:?}"
    );

    // The text commands run scripts directly, and a script can run text commands itself.
    let processor = cw_textcmd::TextCommandProcessor::new();
    cw_addins::textcmd::register(&processor, &manager, std::time::Duration::from_millis(1));
    let scratch = dir.path().join("scratch");
    python::commands::register(
        &processor,
        python::commands::RunScriptFolders {
            scripts: vec![dir.path().join("scripts")],
            ..Default::default()
        },
        scratch,
    );
    let scripts = dir.path().join("scripts");
    std::fs::create_dir_all(&scripts).unwrap();
    std::fs::write(
        scripts.join("direct.py"),
        "import json\nprint('body', __name__.startswith('__main__'))\n\
         def run(context):\n    print('run', json.dumps(context, sort_keys=True))\n",
    )
    .unwrap();
    std::fs::write(scripts.join("args.json"), r#"{"a": 1}"#).unwrap();
    std::fs::write(scripts.join("broken.py"), "raise KeyError('k')\n").unwrap();
    let run = |line: &str| processor.execute(line, cw_textcmd::Origin::External);
    let result = run("Python.RunScript direct.py");
    assert!(result.is_ok(), "{}", result.text);
    assert_eq!(
        result.text,
        "body True\nrun {\"IsApplicationStartup\": false}\n"
    );
    let json = scripts.join("args.json");
    let result = run(&format!(
        "Python.RunScript direct.py \"{}\"",
        json.display()
    ));
    assert!(result.text.contains("\"a\": 1"), "{}", result.text);
    let result = run("Python.RunScript broken.py");
    assert!(!result.is_ok());
    assert!(result.text.contains("KeyError"), "{}", result.text);
    assert!(run("Python.RunScript broken.py /ignoreError").is_ok());
    assert!(!run("Python.RunScript").is_ok());
    assert!(!run("Python.RunScript nowhere.py").is_ok());
    // Palette-only commands are refused from outside the palette.
    assert!(!run("Python.Stats").is_ok());
    let palette = |line: &str| processor.execute(line, cw_textcmd::Origin::Palette);
    assert!(palette("Python.Background /On").text.contains("enabled"));
    assert!(palette("Python.Stats").text.contains("created 0"));
    // A script calls a text command through the application object.
    std::fs::write(
        scripts.join("nested.py"),
        "import cw.core\ndef run(context):\n    \
         print(cw.core.Application.get().executeTextCommand('APIDebug.RecordType 9'))\n",
    )
    .unwrap();
    let mut session = HostSession::new(Rc::clone(&manager), "1.0.0");
    let weak = Rc::downgrade(&processor);
    session.text_commands = Some(Rc::new(move |line: &str| {
        let processor = weak.upgrade().unwrap();
        let result = processor.execute(line, cw_textcmd::Origin::External);
        if result.is_ok() {
            Ok(result.text)
        } else {
            Err(cw_addins::error::AddinError::bad_call(result.text))
        }
    }));
    install_session(session);
    let result = run("Python.RunScript nested.py");
    assert!(result.is_ok(), "{}", result.text);
    assert_eq!(cw_addins::textcmd::recorded_type(), Some(9));
}
