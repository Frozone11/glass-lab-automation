# Dot accuracy analysis (MVP 4 ArUco grasping test)

Requirements: Python 3, `opencv-python`, `numpy`, `matplotlib`, and `pdftoppm` (poppler) for PDF input.

    uv add opencv-python numpy matplotlib
    # 1. Make the target template from an UNMARKED scan (once)
    uv run analyze_dots.py --make-template blank.pdf
    # 2. Measure the test sheets
    uv run analyze_dots.py sheet1.pdf sheet2.pdf sheet3.pdf --csv results.csv
    # 3. (Optional) Check the method against known answers
    uv run validate_method.py blank.pdf sheet2.pdf

Output: per-dot error in the gripper frame (err_x, err_y, |err| in mm), a CSV,
and an overlay PNG per sheet (red = target circle, green = measured dot centre).
Target "C" is the centre crosshair, it is not counted in the 1-10 statistics.

Options:

    --tol 1.427     tolerance in mm (smallest radial clearance finger <-> Ø30 crucible).
                    Each dot is PASS if |err| <= tol. A sheet is PASS if all targets 1-10 pass.
    --margin 0.16   measurement uncertainty in mm; summaries also count dots within tol - margin.
    --plot-dir DIR  folder for accuracy_plot.png / accuracy_plot.pdf (default: current folder)
    --no-show       only save the plot, do not open a window

Example:

    uv run analyze_dots.py sheet1.pdf sheet2.pdf sheet3.pdf --csv results.csv --tol 1.427 --margin 0.16 --no-show

The CSV has a `pass` column (PASS/FAIL per dot). accuracy_plot.png shows the error
vectors with the tol and tol - margin circles, |err| per target, and a statistics box.
If the plot window cannot open (for example Qt on Wayland), the script prints the PNG path and continues.
