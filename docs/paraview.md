# Open a flight trajectory in ParaView

1. On Windows, click **Start**, type **ParaView**, then click the **ParaView** app.
2. In ParaView, click **File → Open**. Paste the full path to a run's `trajectory.csv` in the file name field and click **OK**. In this project, each run stores its CSV under `output/gazebo/`.
3. In the **Properties** panel on the left, click **Apply**. The raw CSV may appear as a spreadsheet.
4. Select `trajectory.csv` in the **Pipeline Browser**. Click **Filters → Alphabetical → Table To Points**. You can also press **Ctrl+Space**, type `Table To Points`, and press **Enter**.
5. In the filter's **Properties**, set **X Column** to `x_m`, **Y Column** to `y_m`, and **Z Column** to `z_m`. Make sure **2D Points** is unchecked if the option is visible. Click **Apply**.
6. Click the **3D Render View**. If ParaView is only showing a spreadsheet, use the split-view button at the top right of the spreadsheet pane and select **Render View** in the new pane. Click the eye beside **TableToPoints** in the **Pipeline Browser** if the path is hidden. Click **Reset Camera** in the 3D view toolbar to fit the points.
7. In the coloring dropdown, change **Solid Color** to `time_s`. Drag in the 3D view to rotate and use the mouse wheel to zoom. To inspect the obstacle margin, switch the color field to `airframe_obstacle_bound_m` on runs that include it.

The visible points follow the recorded path. The path rises at takeoff, moves horizontally, climbs again, moves horizontally, and descends. If the points are hard to see, select **TableToPoints**, search for **Point Size** in **Properties**, and increase it to `5`.

[ParaView GUI guide](https://docs.paraview.org/en/latest/Tutorials/ClassroomTutorials/beginningGUI.html) · [Table To Points example](https://docs.paraview.org/en/v5.11.2/Tutorials/ClassroomTutorials/PythonAndBatchPythonCalculatorProgrammableSourceAndFilter.html)
