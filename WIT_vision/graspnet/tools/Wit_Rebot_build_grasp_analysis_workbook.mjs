#!/usr/bin/env node
/* Build a review workbook from Wit_Rebot_analyze_grasp_execution.py outputs. */

import fs from "node:fs/promises";
import path from "node:path";
import {
  SpreadsheetFile,
  Workbook,
} from "/home/baitian/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@oai/artifact-tool/dist/artifact_tool.mjs";


function parseArgs() {
  const index = process.argv.indexOf("--analysis-dir");
  if (index < 0 || !process.argv[index + 1]) {
    throw new Error("usage: Wit_Rebot_build_grasp_analysis_workbook.mjs --analysis-dir DIR");
  }
  return path.resolve(process.argv[index + 1]);
}


function numericCsvMatrix(matrix, textColumns) {
  return matrix.map((row, rowIndex) => {
    if (rowIndex === 0) return row;
    return row.map((value, columnIndex) => {
      if (textColumns.has(columnIndex) || value === "") return value;
      const number = Number(value);
      return Number.isFinite(number) ? number : value;
    });
  });
}


function styleTable(sheet, rangeAddress, headerAddress) {
  const range = sheet.getRange(rangeAddress);
  range.format.font = { name: "Arial", size: 10, color: "#1F2937" };
  range.format.borders = { preset: "all", style: "thin", color: "#E5E7EB" };
  const header = sheet.getRange(headerAddress);
  header.format.fill = "#1F4E78";
  header.format.font = { name: "Arial", size: 10, bold: true, color: "#FFFFFF" };
  header.format.wrapText = true;
}


function addLineChart(sheet, sourceRanges, title, yTitle, startCell, endCell, colors) {
  const chart = sheet.charts.add("line", sourceRanges);
  chart.setPosition(startCell, endCell);
  chart.title = title;
  chart.titleTextStyle.fontSize = 12;
  chart.titleTextStyle.typeface = "Arial";
  chart.legend = { position: "top", textStyle: { typeface: "Arial", fontSize: 10 } };
  chart.xAxis = { axisType: "textAxis", textStyle: { typeface: "Arial", fontSize: 9 } };
  chart.yAxis = {
    numberFormatCode: "0.000",
    numberFormatSourceLinked: false,
    textStyle: { typeface: "Arial", fontSize: 9 },
  };
  chart.xAxis.title.text = "Elapsed time (s)";
  chart.yAxis.title.text = yTitle;
  chart.series.items.forEach((series, index) => {
    const color = index < colors.length ? colors[index] : "#4472C4";
    series.line = { fill: color, style: "solid", width: 2 };
  });
  return chart;
}


async function main() {
  const analysisDir = parseArgs();
  const trajectoryText = await fs.readFile(path.join(analysisDir, "trajectory_processed.csv"), "utf8");
  const phaseText = await fs.readFile(path.join(analysisDir, "phase_summary.csv"), "utf8");
  const summary = JSON.parse(await fs.readFile(path.join(analysisDir, "summary.json"), "utf8"));

  // Keep the complete 200 Hz data in trajectory_processed.csv.  A 20 Hz view
  // is enough for review and keeps the editable XLSX comfortably responsive.
  const trajectoryLines = trajectoryText.trimEnd().split(/\r?\n/);
  const trajectory20HzText = [
    trajectoryLines[0],
    ...trajectoryLines.slice(1).filter((_, index) => index % 10 === 0),
  ].join("\n");
  const workbook = await Workbook.fromCSV(trajectory20HzText, { sheetName: "Trajectory 20Hz" });
  const trajectory = workbook.worksheets.getItem("Trajectory 20Hz");
  const trajectoryRange = trajectory.getUsedRange();
  const trajectoryMatrix = numericCsvMatrix(trajectoryRange.values, new Set([1, 2]));
  trajectoryRange.values = trajectoryMatrix;
  trajectory.showGridLines = false;
  trajectory.freezePanes.freezeRows(1);
  trajectory.freezePanes.freezeColumns(3);
  styleTable(trajectory, `A1:AP${trajectoryMatrix.length}`, "A1:AP1");
  trajectory.getRange(`A2:A${trajectoryMatrix.length}`).setNumberFormat("0.000");
  trajectory.getRange(`D2:AP${trajectoryMatrix.length}`).setNumberFormat("0.000000");
  trajectory.getRange(`A1:AP${trajectoryMatrix.length}`).format.columnWidth = 14;
  trajectory.getRange(`B1:C${trajectoryMatrix.length}`).format.columnWidth = 24;

  const phaseWorkbook = await Workbook.fromCSV(phaseText, { sheetName: "Phase Summary" });
  const phaseSource = phaseWorkbook.worksheets.getItem("Phase Summary").getUsedRange().values;
  const phaseMatrix = numericCsvMatrix(phaseSource, new Set([0, 1]));
  const phases = workbook.worksheets.add("Phase Summary");
  phases.getRange("A1").write(phaseMatrix);
  phases.showGridLines = false;
  phases.freezePanes.freezeRows(1);
  styleTable(phases, `A1:P${phaseMatrix.length}`, "A1:P1");
  phases.getRange(`C2:P${phaseMatrix.length}`).setNumberFormat("0.000");
  phases.getRange("A:B").format.columnWidth = 26;
  phases.getRange("C:P").format.columnWidth = 16;

  const overview = workbook.worksheets.add("Summary");
  overview.showGridLines = false;
  overview.getRange("A1:H2").merge();
  overview.getRange("A1").values = [["Banana grasp execution analysis"]];
  overview.getRange("A1:H2").format.fill = "#17365D";
  overview.getRange("A1:H2").format.font = { name: "Arial", size: 18, bold: true, color: "#FFFFFF" };
  overview.getRange("A1:H2").format.verticalAlignment = "center";

  const metrics = [
    ["Detection", "Banana confidence", summary.object.confidence, "ratio"],
    ["Detection", "Median camera depth", summary.object.camera_depth_median_m, "m"],
    ["Detection", "Depth 5th percentile", summary.object.camera_depth_p05_m, "m"],
    ["Detection", "Depth 95th percentile", summary.object.camera_depth_p95_m, "m"],
    ["TCP", "Planned grasp optical depth", summary.tcp.planned_grasp_depth_camera_m[2], "m"],
    ["Object", "Base center X", summary.object.base_center_median_m[0], "m"],
    ["Object", "Base center Y", summary.object.base_center_median_m[1], "m"],
    ["Object", "Base center Z", summary.object.base_center_median_m[2], "m"],
    ["Object", "Height above support", summary.object.height_over_support_m, "m"],
    ["TCP", "Planned grasp X", summary.tcp.planned_grasp_base_m[0], "m"],
    ["TCP", "Planned grasp Y", summary.tcp.planned_grasp_base_m[1], "m"],
    ["TCP", "Planned grasp Z", summary.tcp.planned_grasp_base_m[2], "m"],
    ["TCP", "Actual close X", summary.tcp.actual_grasp_during_close_base_m[0], "m"],
    ["TCP", "Actual close Y", summary.tcp.actual_grasp_during_close_base_m[1], "m"],
    ["TCP", "Actual close Z", summary.tcp.actual_grasp_during_close_base_m[2], "m"],
    ["Accuracy", "Final grasp TCP error", summary.accuracy.final_grasp_tcp_error_mm, "mm"],
    ["Accuracy", "Cycle TCP tracking RMS", summary.accuracy.core_tcp_tracking_error_rms_mm, "mm"],
    ["Accuracy", "Cycle TCP tracking 95th percentile", summary.accuracy.core_tcp_tracking_error_p95_mm, "mm"],
    ["Calibration", "Hand-eye translation RMS", summary.object.hand_eye_static_board_translation_rms_m * 1000, "mm"],
    ["Motion", "Moving TCP speed 95th percentile", summary.motion.moving_tcp_speed_p95_m_s, "m/s"],
    ["Motion", "Moving TCP speed maximum", summary.motion.moving_tcp_speed_max_m_s, "m/s"],
    ["Motion", "Moving TCP acceleration 95th percentile", summary.motion.moving_tcp_accel_p95_m_s2, "m/s²"],
    ["Motion", "Moving TCP acceleration maximum", summary.motion.moving_tcp_accel_max_m_s2, "m/s²"],
    ["Timing", "Full log", summary.timing.full_log_s, "s"],
    ["Timing", "Pregrasp-to-retreat cycle", summary.timing.grasp_cycle_pregrasp_to_retreat_s, "s"],
    ["Timing", "Commanded arm motion", summary.timing.commanded_arm_motion_s, "s"],
  ];
  overview.getRange("A4:D4").values = [["Group", "Metric", "Value", "Unit"]];
  overview.getRange("A5").write(metrics);
  styleTable(overview, `A4:D${metrics.length + 4}`, "A4:D4");
  overview.getRange(`C5:C${metrics.length + 4}`).setNumberFormat("0.0000");
  overview.getRange("A:A").format.columnWidth = 16;
  overview.getRange("B:B").format.columnWidth = 38;
  overview.getRange("C:D").format.columnWidth = 16;
  overview.getRange("F4:H4").merge();
  overview.getRange("F4").values = [["Interpretation"]];
  overview.getRange("F4:H4").format.fill = "#D9EAF7";
  overview.getRange("F4:H4").format.font = { name: "Arial", bold: true, color: "#17365D" };
  overview.getRange("F5:H12").merge();
  overview.getRange("F5").values = [[
    "Camera Z is optical depth, while base Z is height in the robot frame. " +
    "TCP tracking is calculated from motor feedback and the robot kinematic model. " +
    "It does not measure structural flex or absolute TCP error with an external tracker. " +
    "Object base coordinates also include the current hand-eye calibration uncertainty."
  ]];
  overview.getRange("F5:H12").format.wrapText = true;
  overview.getRange("F5:H12").format.verticalAlignment = "top";
  overview.getRange("F5:H12").format.fill = "#F3F6F9";
  overview.getRange("F:H").format.columnWidth = 18;
  overview.getRange("A1:H40").format.font = { name: "Arial", size: 10, color: "#1F2937" };
  overview.getRange("A1:H2").format.font = { name: "Arial", size: 18, bold: true, color: "#FFFFFF" };
  overview.freezePanes.freezeRows(4);

  const charts = workbook.worksheets.add("Charts");
  charts.showGridLines = false;
  charts.getRange("A1:L2").merge();
  charts.getRange("A1").values = [["Banana grasp trajectory"]];
  charts.getRange("A1:L2").format.fill = "#17365D";
  charts.getRange("A1:L2").format.font = { name: "Arial", size: 18, bold: true, color: "#FFFFFF" };
  const sampled = [["time_s", "target_z_m", "actual_z_m", "tcp_error_mm", "tcp_speed_m_s", "tcp_acceleration_m_s2"]];
  for (let row = 1; row < trajectoryMatrix.length; row += 1) {
    const source = trajectoryMatrix[row];
    sampled.push([source[0], source[5], source[8], source[9], source[10], source[11]]);
  }
  charts.getRange("A40").write(sampled);
  charts.getRange(`A40:F${39 + sampled.length}`).setNumberFormat("0.000000");
  charts.getRange("A40:F40").format.font = { name: "Arial", bold: true, color: "#FFFFFF" };
  charts.getRange("A40:F40").format.fill = "#5B9BD5";
  const chartEnd = 39 + sampled.length;
  addLineChart(
    charts,
    [charts.getRange(`A40:A${chartEnd}`), charts.getRange(`B40:B${chartEnd}`), charts.getRange(`C40:C${chartEnd}`)],
    "TCP Z target and actual",
    "Base Z (m)",
    "A4",
    "F20",
    ["#4472C4", "#ED7D31"],
  );
  addLineChart(
    charts,
    [charts.getRange(`A40:A${chartEnd}`), charts.getRange(`D40:D${chartEnd}`)],
    "TCP tracking error",
    "Error (mm)",
    "G4",
    "L20",
    ["#C00000"],
  );
  addLineChart(
    charts,
    [charts.getRange(`A40:A${chartEnd}`), charts.getRange(`E40:E${chartEnd}`)],
    "TCP speed",
    "Speed (m/s)",
    "A22",
    "F38",
    ["#0072B2"],
  );
  addLineChart(
    charts,
    [charts.getRange(`A40:A${chartEnd}`), charts.getRange(`F40:F${chartEnd}`)],
    "TCP acceleration",
    "Acceleration (m/s²)",
    "G22",
    "L38",
    ["#009E73"],
  );
  charts.getRange("A:F").format.columnWidth = 14;

  const outputPath = path.join(analysisDir, "banana_grasp_execution_analysis.xlsx");
  const output = await SpreadsheetFile.exportXlsx(workbook);
  await output.save(outputPath);

  const summaryPreview = await workbook.render({
    sheetName: "Summary",
    autoCrop: "all",
    scale: 1,
    format: "png",
  });
  await fs.writeFile(
    path.join(analysisDir, "workbook_summary_preview.png"),
    new Uint8Array(await summaryPreview.arrayBuffer()),
  );
  const chartsPreview = await workbook.render({
    sheetName: "Charts",
    range: "A1:L38",
    scale: 1,
    format: "png",
  });
  await fs.writeFile(
    path.join(analysisDir, "workbook_charts_preview.png"),
    new Uint8Array(await chartsPreview.arrayBuffer()),
  );

  const inspection = await workbook.inspect({
    kind: "sheet,drawing",
    maxChars: 5000,
    tableMaxRows: 4,
    tableMaxCols: 8,
  });
  console.log(JSON.stringify({ outputPath, inspection }, null, 2));
}


await main();
