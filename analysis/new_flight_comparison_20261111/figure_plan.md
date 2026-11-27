# Figure contract

Question: Does joint attitude/gyro-bias estimation improve held-out local-position prediction consistently across the three acquired flights?

Main quantitative grid: spatial prediction RMSE across 0.5, 1 and 2 s position gaps, showing individual matched flights plus mean and sample SD. This is a prediction proxy relative to same-controller withheld observations, never absolute ground truth accuracy.

Supporting two-panel quantitative grid: horizontal and vertical components of the same outcomes, to expose any component-wise regression rather than hide it in the spatial norm. Panels have matched dimensions, fonts, groups and uncertainty definitions.

Backend: Python/matplotlib, consistent with the numerical and existing plotting workflow. Exports: editable PDF/SVG, PNG preview, 600 dpi TIFF; final widths 125 and 180 mm, minimum text 6.5 pt. Source data: per_flight_metrics.csv, n=3 independently recorded flights, each point averages four independently replayed leg windows. Center=mean, spread=sample SD across flights. No significance test or p-values. Thin lines pair methods within the same flight and gap. Small horizontal display offsets separate categories and overlapping flight points; numerical observations are unchanged.

Primary risks: correlated reference observations, small n, sequential battery/environment changes, live method differs from hypothetical replay baselines, missing-output scoring, and fixed-bias deterministic uncertainty assumption. Report all three metrics, output coverage and resets, and retain all flights. Run source, panel-alignment, PDF-text, collision and visual audits.
