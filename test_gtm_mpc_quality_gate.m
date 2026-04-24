function tests = test_gtm_mpc_quality_gate
tests = functiontests(localfunctions);
end

function testQualityGatePasses(testCase)
report = gtm_mpc_quality_audit("gate");

testCase.verifyTrue(report.summary.nonlinear_required_passed);
testCase.verifyEqual(report.summary.failed_required_case_count, 0);
testCase.verifyEqual(report.summary.required_case_count, numel(report.nonlinear.required));
end

function testQualityAuditHasMilReport(testCase)
report = gtm_mpc_quality_audit("gate");

testCase.verifyEqual(numel(report.mil_f8785c.trim_points), 3);
for k = 1:numel(report.mil_f8785c.trim_points)
    point = report.mil_f8785c.trim_points(k);
    testCase.verifyEqual(point.idx, k);
    testCase.verifyGreaterThan(point.trim_eas_kts, 0);
    testCase.verifyTrue(isfield(point, 'short_period_B'));
    testCase.verifyTrue(isfield(point, 'dutch_roll_B'));
    testCase.verifyTrue(isfield(point, 'roll_B'));
    testCase.verifyTrue(isfield(point, 'spiral_B'));
end
end
