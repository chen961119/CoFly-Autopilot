function runInnerSil(work,tags,scenarios,variant)
% Each simulation uses 3 separate native flight nodes. Restore the original DLLs on exit.
root=fileparts(which('runFlightTuningSil'));
if nargin<3,scenarios="probe";end
if nargin<4,variant="probe";end
nodes=fullfile(root,'build','sil','n3');
assert(isfolder(nodes) && ~bdIsLoaded('CoFly_flexible_3_RT'));
oldk=getenv('COFLY_SIL_KACC');oldp=getenv('COFLY_SIL_PROBE');
for b=1:3
    f=sprintf('node_%d.dll',b);
    backup=fullfile(work,'build','original');
    if ~isfolder(backup),mkdir(backup);end
    if ~isfile(fullfile(backup,f)), copyfile(fullfile(nodes,f),backup);end
    assert(isequal(bytes(fullfile(backup,f)),bytes(fullfile(nodes,f))));
end
finish=onCleanup(@() restore(work,nodes,oldk,oldp));
installNodes(work,nodes,variant);
for sc=scenarios
    setenv('COFLY_SIL_PROBE','');
    if sc=="probe",setenv('COFLY_SIL_PROBE','1');end
    for tag=tags
        fprintf('BEGIN %s %s %s\n',sc,tag,string(datetime('now')));
        folder=fullfile(work,sc,tag);
        assert(~isfolder(folder));
        k=strtrim(fileread(fullfile(work,'profiles',tag,'kacc.txt')));
        setenv('COFLY_SIL_KACC',k);
        runInnerTrial(tag,char(sc),work);
        for b=1:3
            file=sprintf('air_%d.bin',b);
            src=fullfile(work,'build',variant,file);
            copyfile(src,fullfile(folder,file));
            f=fopen(src,'rb');assert(f>0);
            data=fread(f,[14 Inf],'*single')';fclose(f);
            assert(all(isfinite(data),'all') && all(abs(double(data(:,13))-str2double(k))<1e-6));
            assert(all(data(:,2)>=10 & data(:,2)<=20));
            assert(all(abs(double(data(:,3))+275.768*(double(data(:,2))/15).^2)<.001));
            assert(any(data(:,14)>0)==(sc=="probe"));
        end
        fprintf('DONE %s %s %s\n',sc,tag,string(datetime('now')));
    end
end
end
function restore(work,nodes,k,p)
setenv('COFLY_SIL_KACC',k);setenv('COFLY_SIL_PROBE',p);
installNodes(work,nodes,"original");
end
function installNodes(work,nodes,tag)
for b=1:3
    file=sprintf('node_%d.dll',b);
    src=fullfile(work,'build',tag,file);dest=fullfile(nodes,file);
    if ~isequal(bytes(src),bytes(dest))
        copyfile(src,dest);
        assert(isequal(bytes(src),bytes(dest)))
    end
end
fprintf('Verified binary for %s on A B C\n',tag);
end
function v=bytes(path)
f=fopen(path,'rb');assert(f>0);clean=onCleanup(@() fclose(f));v=fread(f,Inf,'*uint8');
end
