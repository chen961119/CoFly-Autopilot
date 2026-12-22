function exe=coflyPython()
% 只使用 Python 3 标准库。优先 Windows Python Launcher。
for item={'py -3','python','python3'}
    [status,out]=system([item{1} ' -c "import sys; assert sys.version_info >= (3,10); print(sys.executable)"']);
    if status==0 && isfile(strtrim(out))
        exe=strtrim(out);
        fprintf('  Python  %s\n',exe)
        return
    end
end
error('CoFly:Python','未找到 Python 3.10 或更新版本。请安装后将 py 或 python 加入 PATH。')
end
