# FreeCAD documents that open properly in the FreeCAD window.
#
# The trap this exists for: `freecadcmd` has no GUI, so FreeCAD saves the shapes and **no view data at all**. Opened in
# the FreeCAD window the file is grey and every part is hidden, which looks like a broken model and is not. The fix is
# to write `GuiDocument.xml` into the saved .FCStd by hand, which `write_view_data` does.
#
# A generator gives both functions the same `parts` list it builds everything else from: (name, shape, colour, group,
# material), plus a `transp(name, group) -> 0..100` if anything should be see-through.
import FreeCAD as App


def new_doc(name, parts, transp=None):
    """One document, parts in a group each, coloured when there is a window to colour them in."""
    t = transp or (lambda n, g: 0)
    doc = App.newDocument(name)
    grp = {}
    for n, s, col, g, _ in parts:
        if g not in grp:
            grp[g] = doc.addObject("App::DocumentObjectGroup", g)
        o = doc.addObject("Part::Feature", n)
        o.Shape = s
        grp[g].addObject(o)
        if App.GuiUp:
            o.ViewObject.ShapeColor = col
            o.ViewObject.Transparency = t(n, g)
    doc.recompute()
    return doc


def write_view_data(path, parts, transp=None, source="castor-cad"):
    """Put the view data into a saved .FCStd by hand, so the window shows the parts, coloured and visible.

    An .FCStd is a zip; the window reads `GuiDocument.xml` from it, with one entry per object, and each object's colour
    in its own little binary file (App::PropertyMaterialList version 3: the count, then one material of 72 bytes).
    Everything but the diffuse colour and the transparency is FreeCAD 1.0's default material, copied from a file it
    saved itself; get the layout wrong and FreeCAD drops the whole lot, colours and visibility with it."""
    import struct, zipfile
    t_of = transp or (lambda n, g: 0)
    DEFAULT_UUID = b"7f9fd73b-50c9-41d8-b7b2-575a030c1eeb"
    def material(col, transp):
        r, g, b = (max(0, min(255, int(round(v * 255)))) for v in col)
        return (struct.pack("<I", 1)
                + bytes((0xFF, 0x55, 0x55, 0x55))        # ambient, as [alpha, blue, green, red]
                + bytes((0x00, b, g, r))                 # diffuse: the part's colour
                + bytes((0xFF, 0x88, 0x88, 0x88))        # specular
                + bytes((0xFF, 0x00, 0x00, 0x00))        # emissive
                + struct.pack("<ffII", 0.9, transp / 100.0, 0, 0)
                + struct.pack("<I", len(DEFAULT_UUID)) + DEFAULT_UUID)
    mats, views = {}, []
    for n, _, col, g, _ in parts:
        t = t_of(n, g); f = f"ShapeAppearance{len(mats) or ''}"; mats[f] = material(col, t)
        views.append(f"""        <ViewProvider name="{n}" expanded="0">
            <Properties Count="3" TransientCount="0">
                <Property name="ShapeAppearance" type="App::PropertyMaterialList" status="1">
                    <MaterialList file="{f}" version="3"/>
                </Property>
                <Property name="Transparency" type="App::PropertyPercent" status="1">
                    <Integer value="{t}"/>
                </Property>
                <Property name="Visibility" type="App::PropertyBool" status="1">
                    <Bool value="true"/>
                </Property>
            </Properties>
        </ViewProvider>""")
    for g in dict.fromkeys(p[3] for p in parts):                      # the groups: visible, nothing to colour
        views.append(f"""        <ViewProvider name="{g}" expanded="0">
            <Properties Count="1" TransientCount="0">
                <Property name="Visibility" type="App::PropertyBool" status="1">
                    <Bool value="true"/>
                </Property>
            </Properties>
        </ViewProvider>""")
    # FreeCAD's reader wants all three blocks: it reads Expand because the HasExpansion attribute is there, and
    # Camera whether or not there is one. Leave either out and it gives up on the file, silently but for one line.
    cam = ("OrthographicCamera {&#10;  viewportMapping ADJUST_CAMERA&#10;  position 0 0 1&#10;  orientation 0 0 1  0&#10;"
           "  nearDistance 0.999&#10;  farDistance 10.01&#10;  aspectRatio 1&#10;  focalDistance 5&#10;  height 400&#10;&#10;}&#10;")
    xml = (f"<?xml version='1.0' encoding='utf-8'?>\n<!-- Written by {source}: FreeCAD run without a"
           " window saves no view data -->\n<Document SchemaVersion=\"1\" HasExpansion=\"1\">\n    <Expand />\n"
           f"    <ViewProviderData Count=\"{len(views)}\">\n" + "\n".join(views) +
           f"\n    </ViewProviderData>\n    <Camera settings=\"{cam}\"/>\n</Document>\n")
    old = zipfile.ZipFile(path)
    keep = [(i, old.read(i.filename)) for i in old.infolist() if i.filename not in mats and i.filename != "GuiDocument.xml"]
    old.close()
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for i, data in keep: z.writestr(i, data)
        z.writestr("GuiDocument.xml", xml)
        for f, data in mats.items(): z.writestr(f, data)


def fit_window(names):
    """In the FreeCAD window: show each named document from a sensible angle. Does nothing without a window."""
    if not App.GuiUp:
        return
    import FreeCADGui as Gui
    for dn, view in names:
        App.setActiveDocument(dn)
        Gui.ActiveDocument = Gui.getDocument(dn)
        getattr(Gui.ActiveDocument.ActiveView, view)()
        Gui.SendMsgToActiveView("ViewFit")
