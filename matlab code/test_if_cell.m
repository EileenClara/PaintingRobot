x = {[], 'revolute', 'prismatic', 'fixed'};
fprintf('class: %s, size: %dx%d\n', class(x), size(x,1), size(x,2));
try
    if x
        fprintf('if passed (entered block)\n');
    else
        fprintf('if passed (skipped block)\n');
    end
catch ME
    fprintf('if FAILED: %s\n', ME.message);
end
