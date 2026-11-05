function perf = apply_uiuc_correction(perf, D_in)
% Scales APC PER3 thrust and power coefficients to match UIUC wind tunnel
% data. APC's simulation runs low on big props: across the 8 APC electric
% props 16-21 in that UIUC measured (16x8, 16x10, 16x12, 18x8, 18x10,
% 18x12, 20x10, 21x13), static APC Ct averaged 0.861 x UIUC and Cp 0.909 x UIUC.
% Static data only: at cruise a 7-10% gap to UIUC-based numbers remains.
% Only applied to props 14 in and up (smaller props go the other way).
%
% perf is the cell array from extract_rpm_performance. Column 4 is Ct and
% column 5 is Cp, the two columns calculate_propeller_performance uses.

CT_RATIO = 0.861;   % APC Ct / UIUC Ct
CP_RATIO = 0.909;   % APC Cp / UIUC Cp

if D_in < 14
    return;
end
for i = 1:numel(perf)
    perf{i}(:, 4) = perf{i}(:, 4) / CT_RATIO;
    perf{i}(:, 5) = perf{i}(:, 5) / CP_RATIO;
end
end
