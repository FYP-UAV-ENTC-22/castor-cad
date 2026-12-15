# Off-screen pictures of the CAD (VTK, no FreeCAD window). Used by payload_rig.py when RIG_SHOTS=1.
import math
import vtk

def _actor(shape, colour, opacity=1.0, edges=True, tol=0.15):
    acts = []
    pts, tris = shape.tessellate(tol)
    P = vtk.vtkPoints(); [P.InsertNextPoint(*p) for p in pts]
    T = vtk.vtkCellArray()
    for t in tris:
        T.InsertNextCell(3); [T.InsertCellPoint(i) for i in t]
    pd = vtk.vtkPolyData(); pd.SetPoints(P); pd.SetPolys(T)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SplittingOn(); n.SetFeatureAngle(30); n.ConsistencyOn()
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort()); m.ScalarVisibilityOff()
    a = vtk.vtkActor(); a.SetMapper(m); pr = a.GetProperty()
    pr.SetColor(*colour); pr.SetOpacity(opacity); pr.SetAmbient(0.28); pr.SetDiffuse(0.75); pr.SetSpecular(0.08)
    acts.append(a)
    if edges:
        LP, LC = vtk.vtkPoints(), vtk.vtkCellArray()
        for e in shape.Edges:
            try: d = [e.Vertexes[0].Point, e.Vertexes[-1].Point] if e.Curve.TypeId == "Part::GeomLine" else e.discretize(Deflection=0.1)
            except Exception: continue
            LC.InsertNextCell(len(d))
            for q in d: LC.InsertCellPoint(LP.InsertNextPoint(*q))
        lp = vtk.vtkPolyData(); lp.SetPoints(LP); lp.SetLines(LC)
        lm = vtk.vtkPolyDataMapper(); lm.SetInputData(lp); lm.SetResolveCoincidentTopologyToPolygonOffset()
        la = vtk.vtkActor(); la.SetMapper(lm); la.GetProperty().SetColor(0.08, 0.08, 0.1); la.GetProperty().SetLineWidth(1.6)
        la.GetProperty().SetOpacity(min(1.0, opacity + 0.35)); la.GetProperty().LightingOff(); acts.append(la)
    return acts

def picture(path, items, direction, up, size=(2400, 1500), zoom=1.0, parallel=True, focus=None, scale=None, bg=(1, 1, 1)):
    """items: (shape, colour, opacity). direction: from the object towards the camera."""
    ren = vtk.vtkRenderer(); ren.SetBackground(*bg); ren.SetUseDepthPeeling(1); ren.SetMaximumNumberOfPeels(8)
    for s, c, o in items:
        for a in _actor(s, c, o): ren.AddActor(a)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.SetMultiSamples(0); win.SetAlphaBitPlanes(1); win.SetSize(*size); win.AddRenderer(ren)
    ren.UseFXAAOn()
    cam = ren.GetActiveCamera(); cam.SetParallelProjection(parallel)
    b = ren.ComputeVisiblePropBounds(); f = focus or [(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2]
    k = math.sqrt(sum(d * d for d in direction)); cam.SetFocalPoint(*f); cam.SetPosition(*[q + 2500 * d / k for q, d in zip(f, direction)]); cam.SetViewUp(*up)
    if focus is None: ren.ResetCamera()
    ren.ResetCameraClippingRange()
    if scale: cam.SetParallelScale(scale)
    cam.Zoom(zoom)
    kit = vtk.vtkLightKit(); kit.SetKeyLightIntensity(0.95); kit.AddLightsToRenderer(ren)
    win.Render(); g = vtk.vtkWindowToImageFilter(); g.SetInput(win); g.ReadFrontBufferOff(); g.Update()
    w = vtk.vtkPNGWriter(); w.SetFileName(path); w.SetInputConnection(g.GetOutputPort()); w.Write(); win.Finalize()
