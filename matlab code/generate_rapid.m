%% generate_rapid.m
% 把喷涂路径转成 ABB RAPID 程序 (PaintPipe.mod), 可加载到真实控制器。
% 与 Python 版 PaintPipe.mod 生成逻辑对齐。

function generate_rapid(path, pipe, outFile)
    if nargin < 3
        outFile = 'PaintPipe.mod';
    end

    cx = pipe(1); cy = pipe(2); cz = pipe(3);
    r  = pipe(4); L = pipe(5);

    fid = fopen(outFile, 'w', 'n', 'UTF-8');
    if fid < 0
        error('无法打开文件 %s', outFile);
    end

    % ====== 头部 ======
    fprintf(fid, '%%FILE: %s\n', outFile);
    fprintf(fid, '%% 由 MATLAB 版喷涂仿真自动生成 (基于 IRB5400)\n');
    fprintf(fid, 'MODULE PaintPipe\n');
    fprintf(fid, '\n');
    fprintf(fid, '    PERS tooldata sprayGun := [TRUE,[[0,0,150],[1,0,0,0]],[1,[0,0,0],[1,0,0,0],0,0,0]];\n');
    fprintf(fid, '    TASK PERS wobjdata pipe := [FALSE,TRUE,"",[[%g,%g,%g],[1,0,0,0]],[[%g,%g,%g],[1,0,0,0]]];\n', ...
            cx/1000, cy/1000, cz/1000,  r/1000, 0, L/1000);
    fprintf(fid, '    PERS coldata colRed    := [1,0,0,0];\n');
    fprintf(fid, '    PERS coldata colBlue   := [2,0,0,0];\n');
    fprintf(fid, '    PERS coldata colYellow := [3,0,0,0];\n');
    fprintf(fid, '\n');
    fprintf(fid, '    VAR signaldo doSpray  := [FALSE,0,0,"","DO10_SPRAY",0,0,0];\n');
    fprintf(fid, '    VAR signaldo doColor1 := [FALSE,0,0,"","DO1_COLOR1_RED",0,0,0];\n');
    fprintf(fid, '    VAR signaldo doColor2 := [FALSE,0,0,"","DO2_COLOR2_BLUE",0,0,0];\n');
    fprintf(fid, '    VAR signaldo doColor3 := [FALSE,0,0,"","DO3_COLOR3_YELLOW",0,0,0];\n');
    fprintf(fid, '\n');
    fprintf(fid, '    PROC PaintReset()\n');
    fprintf(fid, '        SetDO doSpray, 0;\n');
    fprintf(fid, '        SetDO doColor1, 0;\n');
    fprintf(fid, '        SetDO doColor2, 0;\n');
    fprintf(fid, '        SetDO doColor3, 0;\n');
    fprintf(fid, '    ENDPROC\n');
    fprintf(fid, '\n');

    % ====== robtarget 路径点 ======
    fprintf(fid, '    ! 喷涂路径点 (单位 m, 已经在工作对象 pipe 的局部坐标内)\n');
    for k = 1:size(path, 1)
        x = path(k,1)/1000;  y = path(k,2)/1000;  z = path(k,3)/1000;
        % 简化: 用标准姿态 (四元数 1,0,0,0), 真实项目应代入 IK 输出的 R
        fprintf(fid, '    PERS robtarget p%d := [[%g,%g,%g],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];\n', ...
                k, x, y, z);
    end
    fprintf(fid, '\n');

    % ====== 主程序 ======
    fprintf(fid, '    PROC main()\n');
    fprintf(fid, '        PaintReset;\n');
    fprintf(fid, '        MoveJ p1, v200, zFine, sprayGun \\WObj:=pipe;\n');
    fprintf(fid, '\n');

    colorNames = {'colRed', 'colBlue', 'colYellow'};
    colorDOs   = {'doColor1', 'doColor2', 'doColor3'};
    segStart   = [1, 152, 303];   % 三段起点索引 (1-based)
    segEnd     = [151, 302, 453];

    for ci = 1:3
        fprintf(fid, '        ! ===== 颜色段 %d: %s =====\n', ci, colorNames{ci});
        fprintf(fid, '        SetDO %s, 1;\n', colorDOs{ci});
        fprintf(fid, '        SetDO doSpray, 1;\n');
        for k = segStart(ci):segEnd(ci)
            if k == segStart(ci)
                fprintf(fid, '        PaintL p%d, v200, z5, %s \\WObj:=pipe;\n', k, colorNames{ci});
            else
                fprintf(fid, '        PaintL p%d, v200, z1, %s \\WObj:=pipe;\n', k, colorNames{ci});
            end
        end
        fprintf(fid, '        SetDO doSpray, 0;\n');
        fprintf(fid, '        SetDO %s, 0;\n', colorDOs{ci});
        fprintf(fid, '\n');
    end

    fprintf(fid, '        PaintReset;\n');
    fprintf(fid, '    ENDPROC\n');
    fprintf(fid, '\n');
    fprintf(fid, 'ENDMODULE\n');

    fclose(fid);
    fprintf('✓ RAPID 程序已生成: %s (共 %d 个 robtarget)\n', outFile, size(path,1));
end
