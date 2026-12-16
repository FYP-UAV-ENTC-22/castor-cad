# Shared CAD helpers for every castor-cad assembly (payload_rig/, drone_mount/, ...).
# Nothing in here knows about a particular part: shapes, exporters, mass and inertia, sheet nesting, pictures.
# An assembly script puts the repository root on sys.path and imports what it needs:
#
#   HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
#   sys.path[:0] = [HERE, ROOT]
#   from lib.shapes import box, cyl, prism
