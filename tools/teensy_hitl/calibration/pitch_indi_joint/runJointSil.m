function runJointSil(work,tags,scenarios,variant)
% Each simulation uses 3 separate native flight nodes. Restore the original DLLs on exit.
root=fileparts(which('runFlightTuningSil'));
if nargin<3,scenarios="probe";end
if nargin<4,variant="probe";end
nodes=fullfile(root,'build','sil','n3');
assert(isfolder(nodes) && ~bdIsLoaded('CoFly_flexible_3_RT'));
keys={'COFLY_SIL_KACC','COFLY_SIL_PROBE','COFLY_TEST_ALPHA','COFLY_TEST_ACC_HZ','COFLY_REF_LIMIT'};
prev=cellfun(@getenv,keys,'UniformOutput',false);
for b=1:3
    f=sprintf('node_%d.dll',b);
    backup=fullfile(work,'build','original');
    if ~isfolder(backup),mkdir(backup);end
    if ~isfile(fullfile(backup,f)), copyfile(fullfile(nodes,f),backup);end
    assert(isequal(bytes(fullfile(backup,f)),bytes(fullfile(nodes,f))));
end
finish=onCleanup(@() restore(work,nodes,keys,prev));
installNodes(work,nodes,variant);
for sc=scenarios
    setenv('COFLY_SIL_PROBE','');
    if sc=="probe" || sc=="rate",setenv('COFLY_SIL_PROBE','1');end
    setenv('COFLY_TEST_ALPHA','');
    if sc=="probe",setenv('COFLY_TEST_ALPHA','1');end
    for tag=tags
        fprintf('BEGIN %s %s %s\n',sc,tag,string(datetime('now')));
        folder=fullfile(work,sc,tag);
        assert(~isfolder(folder));
        params=sscanf(fileread(fullfile(work,'profiles',tag,'test.txt')),'%f');
        setenv('COFLY_TEST_ACC_HZ',num2str(params(2)));
        setenv('COFLY_REF_LIMIT',num2str(params(3)));
        if tag=="pid",k='0';else,k='0.7';end
        setenv('COFLY_SIL_KACC',k);
        runJointTrial(tag,char(sc),work);
        if variant=="clean"
            for stem=["tracking","response","aileron","segments","elevator","indi"]
                fname=stem+".csv";
                assert(isequal(bytes(fullfile(folder,fname)),bytes(fullfile(work,sc,'p28',fname))),fname);
            end
            fprintf('IDENTICAL %s 6 full CSVs against p28\n',sc);
            continue
        end
        for b=1:3
            file=sprintf('air_%d.bin',b);
            src=fullfile(work,'build',variant,file);
            copyfile(src,fullfile(folder,file));
            f=fopen(src,'rb');assert(f>0);
            data=fread(f,[14 Inf],'*single')';fclose(f);
            assert(all(isfinite(data),'all') && all(abs(double(data(:,13))-str2double(k))<1e-6));
            assert(all(data(:,2)>=10-.01*(ismember(sc,["soft","hard"]) || ismember(tag,["gj35","gj140","j28s","j28h","jns","jnh"])) & data(:,2)<=20));
            if tag~="pid",assert(all(abs(double(data(:,3))+params(1)*(double(data(:,2))/15).^2)<.001));end
            assert(any(data(:,14)>0)==(sc=="probe" || sc=="rate"));
        end
        fprintf('DONE %s %s %s\n',sc,tag,string(datetime('now')));
    end
end
end
function restore(work,nodes,keys,prev)
for m=1:numel(keys),setenv(keys{m},prev{m});end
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
