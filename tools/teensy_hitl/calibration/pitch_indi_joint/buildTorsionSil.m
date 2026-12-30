function buildTorsionSil()
% Build an isolated S-function, no edits to the checked-in plant, case or MEX.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(root,'scripts'));
out=fullfile(root,'runs','pitch_indi_joint_work','torsion');
if ~isfolder(out),mkdir(out);end
prev=pwd;clean=onCleanup(@() cd(prev));cd(out);
job=buildFlexible();
j=find(strcmp({job.sources.name},'TonyAircraft.cpp'));assert(isscalar(j));
s=fullfile(job.sources(j).folder,'TonyAircraft.cpp');
orig=fileread(s);assert(count(orig,'    simpleFEM();')==1);
src=strrep(orig,'    simpleFEM();',strjoin({ ...
'    // SIL experiment. Preserve case validation, initial state and all other compliances.', ...
'    double gj = 70.;', ...
'    if(path.find("case3_GJ35.bin")!=std::string::npos) gj=35.;', ...
'    if(path.find("case3_GJ140.bin")!=std::string::npos) gj=140.;', ...
'    require(count==3 && path.find("case3_GJ"+std::to_string(int(gj))+".bin")!=std::string::npos,"Stiffness trial");', ...
'    for(int e=0;e<4*count;++e){', ...
'        require(std::abs(beams[e].C(3,3)-1./70.)<1e-12,"Nominal torsion");', ...
'        beams[e].C(3,3) = 1./gj;', ...
'    }', ...
'    simpleFEM();'},newline));
writeText('TonyAircraft.cpp',src);
job.args{end+1}=['-I' job.sources(j).folder];
job.sources(j)=dir('TonyAircraft.cpp');
sf=job.targets{2};
job.args{end+1}=['-I' fileparts(sf)];
writeText('flexible_torsion_sfun.cpp',strrep(fileread(sf),'#define S_FUNCTION_NAME flexible_sfun','#define S_FUNCTION_NAME flexible_torsion_sfun'));
job.targets={fullfile(out,'flexible_torsion_sfun.cpp')};
for gj=[35 70 140]
    copyfile(fullfile(root,'plants','flexible','data','case3.bin'),fullfile(out,sprintf('case3_GJ%d.bin',gj)));
end
compileHILMex(out,job);
fprintf('Torsion SIL ready.\n');
end
function writeText(p,body)
f=fopen(p,'w','n','UTF-8');assert(f>0);closer=onCleanup(@()fclose(f));fprintf(f,'%s',body);
end
