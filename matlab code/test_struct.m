s = struct('a', 0, 'b', {{'rev', 'prism'}});
fprintf('size: %dx%d\n', size(s,1), size(s,2));
inner_cell = s.b;
fprintf('inner_cell class: %s, size: %dx%d\n', class(inner_cell), size(inner_cell,1), size(inner_cell,2));
val = inner_cell{1};
fprintf('val: %s\n', val);
s.b = val;
disp(s);
