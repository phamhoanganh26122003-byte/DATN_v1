function import_cad_v2()
root=fileparts(fileparts(mfilename('fullpath')));xml=fullfile(root,'cad','robot.xml');
assert(isfile(xml),'V2:NeedCAD','CAN_CLAUDE_XUAT_CAD: export fresh robot.xml + all STEP into cad/.');
old=pwd;cleanup=onCleanup(@()cd(old));cd(fullfile(root,'cad'));
fallback=xmlread('robot_fallback_M2026.xml');doc=xmlread(xml);
parts=fallback.getElementsByTagName('Part');target=containers.Map;
for k=0:parts.getLength-1,p=parts.item(k);name=char(p.getAttribute('name'));m=p.getElementsByTagName('Mass');target(name)=str2double(char(m.item(0).getTextContent));end
parts=doc.getElementsByTagName('Part');total=0;
assert(parts.getLength==29,'Expected 29 solid instances, got %d',parts.getLength);
for k=0:parts.getLength-1
 p=parts.item(k);name=char(p.getAttribute('name'));assert(target.isKey(name),'Unmapped new CAD solid %s; no guessed mass mapping',name);
 m=p.getElementsByTagName('Mass');prev=str2double(char(m.item(0).getTextContent));mnew=target(name);assert(prev>0);
 m.item(0).setTextContent(sprintf('%.17g',mnew));ii=p.getElementsByTagName('Inertia');vals=sscanf(char(ii.item(0).getTextContent),'%f');ii.item(0).setTextContent(sprintf('%.17g ',vals*mnew/prev));total=total+mnew;
end
assert(abs(total-18.1066023377)<.01,'XML total mass mismatch');
a=doc.getElementsByTagName('GeometryFile');
for k=0:a.getLength-1,n=char(a.item(k).getAttribute('name'));assert(~contains(n,':'),'Use local relative STEP paths');assert(isfile(n),'Missing STEP %s',n);end
xmlwrite('robot_M2026.xml',doc);
% smimport chi nhan TEN (khong duong dan): tao model + DataFile trong thu muc hien tai (cad), sau do luu model vao model\
if bdIsLoaded('robot_v2_co_cau'),bdclose('robot_v2_co_cau');end
smimport('robot_M2026.xml','ModelName','robot_v2_co_cau','DataFileName','robot_v2_DataFile','ModelSimplification','bringJointsToTop');
m='robot_v2_co_cau';closer=onCleanup(@()bdclose(m));
assert(numel(find_system(m,'SearchDepth',1,'ReferenceBlock','sm_lib/Joints/Revolute Joint'))==6,'Need exactly six revolute joints');
run(fullfile(root,'cad','robot_v2_DataFile.m'));
assert(numel(smiData.Solid)==29,'DataFile must contain 29 solids');assert(abs(sum([smiData.Solid.mass])-total)<1e-8,'Imported mass does not match XML');
pre='v2r=fileparts(fileparts(which(''workspace_v2.m'')));if isempty(v2r),v2r=pwd;if ~isfolder(fullfile(v2r,''controller'')),v2r=fileparts(v2r);end;end;addpath(fullfile(v2r,''controller''),fullfile(v2r,''model''),fullfile(v2r,''sim''),fullfile(v2r,''stm32''),fullfile(v2r,''cad''));';
set_param(m,'PreLoadFcn',pre,'InitFcn','run(which(''robot_v2_DataFile.m''));','SimMechanicsOpenEditorOnUpdate','off');
mc=find_system(m,'SearchDepth',1,'ReferenceBlock','sm_lib/Utilities/Mechanism Configuration');
if ~isempty(mc),op=get_param(mc{1},'ObjectParameters');if isfield(op,'GravityVector'),set_param(mc{1},'GravityVector','[0 -9.80665 0]');elseif isfield(op,'Gravity'),set_param(mc{1},'Gravity','[0 -9.80665 0]');end,end
hws=get_param(m,'ModelWorkspace');hws.FileName='robot_v2_DataFile.m';
save_system(m,fullfile(root,'model','robot_v2_co_cau.slx'));fprintf('Imported mass %.12f kg: 29 solids, six revolute joints. Geometry reconciliation with stored physics still required.\n',total);
end
