"""Opens the finished motor in the FreeCAD app, colours it and saves it. ROOT is the project folder."""
import json
import os

import FreeCAD as App
import FreeCADGui as Gui

here = os.path.join(ROOT, "cad")  # noqa: F821  ROOT is given by the caller
if "motor" in App.listDocuments():
    App.closeDocument("motor")
doc = App.openDocument(os.path.join(here, "motor.FCStd"))
for p in json.load(open(os.path.join(here, "parts.json"))):
    v = doc.getObject(p["name"]).ViewObject
    v.Deviation, v.AngularDeflection = 0.5, 40        # light enough for the 180 turns of wire
    v.ShapeColor, v.DisplayMode = tuple(p["color"]), "Shaded"
Gui.activeDocument().activeView().viewIsometric()
Gui.SendMsgToActiveView("ViewFit")
doc.save()
