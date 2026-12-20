function write_numbers(file,prefix,values)
% Write each field of values as a LaTeX macro, e.g. \simPidLastPass.
fid = fopen(file,'w');
fprintf(fid,'%% Written by the MATLAB launchers. Do not edit.\n');
names = fieldnames(values);
for k = 1:numel(names)
    fprintf(fid,'\\newcommand{\\%s%s}{%s}\n',prefix,names{k},values.(names{k}));
end
fclose(fid);
end
