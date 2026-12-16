function buildMultibody()
root=fileparts(fileparts(mfilename('fullpath')));
out=fullfile(root,'build');
if ~isfolder(out), mkdir(out); end
args={'-R2018a','-O',['-I' fullfile(matlabroot,'simulink','include')]};
mb=fullfile(root,'plants','multibody','cpp');
args=[args {'-DNDEBUG',['-I' fullfile(mb,'include')],['-I' fullfile(mb,'matlab_bridge')],['-I' fullfile(mb,'third_party','eigen3')]}];
sources=dir(fullfile(mb,'src','*.cpp'));
objects={};
for f=sources'
    mex(args{:},'-c',fullfile(f.folder,f.name));
    [~,base]=fileparts(f.name);
    obj=dir([base '.o*']);
    objects{end+1}=obj(1).name;
end
mex(args{:},'-outdir',out,fullfile(mb,'mex','multibody_mex.cpp'),objects{:});
mex(args{:},'-outdir',out,fullfile(mb,'simulink','multibody_sfun.cpp'),objects{:});
mex(args{:},'-outdir',out,fullfile(mb,'simulink','fleet_sfun.cpp'),objects{:});
end
