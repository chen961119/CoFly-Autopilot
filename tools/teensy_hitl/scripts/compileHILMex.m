function compileHILMex(out,varargin)
% 每次 mex 调用计为一项，同一阶段的所有模块共用一条进度条。
if ~isfolder(out), mkdir(out); end
total=sum(cellfun(@(job) numel(job.sources)+numel(job.targets),varargin));
done=0;
desktop=usejava('desktop');
previousLength=0;
finishLine=onCleanup(@()fprintf('\n')); %#ok<NASGU>
for j=1:numel(varargin)
    job=varargin{j};
    objects=cell(1,numel(job.sources));
    for k=1:numel(job.sources)
        showProgress(job.name)
        f=job.sources(k);
        mex('-silent',job.args{:},'-c',fullfile(f.folder,f.name));
        [~,base]=fileparts(f.name);
        obj=dir([base '.o*']);
        objects{k}=obj(1).name;
        done=done+1;
    end
    for k=1:numel(job.targets)
        showProgress(job.name)
        mex('-silent',job.args{:},'-outdir',out,job.targets{k},objects{:});
        done=done+1;
    end
end
showProgress(job.name)

    function showProgress(name)
        width=30;
        filled=floor(width*done/total);
        bar=[repmat('=',1,filled) blanks(width-filled)];
        line=sprintf('  [%s] %3d%%  (%d/%d)  %-9s',bar,floor(100*done/total),done,total,name);
        if previousLength>0
            if desktop
                fprintf('%s',repmat(sprintf('\b'),1,previousLength))
            else
                fprintf('\r')
            end
        end
        fprintf('%s',line)
        previousLength=numel(line);
        drawnow nocallbacks
    end
end
