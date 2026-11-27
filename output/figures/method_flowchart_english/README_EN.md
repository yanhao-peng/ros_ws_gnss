# Method figure

This original vector figure corresponds to the current method manuscript. The supplied research diagrams were consulted for palette, grouping, layout and information hierarchy only. All components and sensor/vehicle icons were drawn anew. No reference images, logos, experimental observations or unrelated model components are embedded.

## Files

- `IMU_GNSS_ESKF_Method_EN.pdf`: vector PDF with searchable text and embedded fonts, for manuscript inclusion.
- `IMU_GNSS_ESKF_Method_EN.svg`: editable vector source with live text and stable component identifiers.
- `IMU_GNSS_ESKF_Method_EN.png`: 600 dpi image.
- `IMU_GNSS_ESKF_Method_EN.tiff`: 600 dpi TIFF with lossless compression.
- `figure_caption_EN.md`: complete English caption.
- `figure_caption_EN.tex`: corresponding LaTeX caption.

The final dimensions are 183 mm × 126.29 mm. Ordinary text is 6.5–7 pt; subscripts are 5 pt. SVG uses Arial and Segoe UI Symbol. PDF embeds the fonts actually used. Keep the full figure at approximately its designed width to preserve readability.

## Scientific scope and editing

The three regions show measurement sources, the external ESKF and position feedback. They are complementary process regions, not comparative quantitative panels. Solid arrows carry data or control; the dashed arrow denotes posterior recursion. The two named FCU-position ports intentionally refer to the same data stream, replacing a long crossing wire. State time indices refer to estimator events; control-command time indices are omitted.

The figure abstracts the FCU's internal estimators, complete physical sensor loop, actuator dynamics and run-time protection logic. It assumes the GNSS mode and vertical-position source described in the manuscript. It does not claim that upstream position noise is independent of IMU noise, that position observations constitute ground truth, or that the figure demonstrates improved experimental accuracy.

SVG groups use `n:` for components, `c:` for process regions, `e:` for arrows and `port:` for named terminals. Text and geometry can be modified in a vector editor. Final journal-specific dimensions and file requirements should be applied after the target journal is selected.

The final SVG structural and font-size audit passed. The PDF glyph-size audit found no text below 5 pt. The rendered PDF collision audit found 0 errors and 0 warnings. Both SVG and PDF renders were inspected for symbols, arrow routing, label placement and readability.
