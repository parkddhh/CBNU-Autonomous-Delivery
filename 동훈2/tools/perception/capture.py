import gi,subprocess,re,sys
gi.require_version('Gdk','3.0')
from gi.repository import Gdk,GdkX11
tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
wid=int(re.search(r'(0x\w+) ".*boxes.rviz.* - RViz"',tree)[1],16)
w=GdkX11.X11Window.foreign_new_for_display(Gdk.Display.get_default(),wid)
Gdk.pixbuf_get_from_window(w,0,0,w.get_width(),w.get_height()).savev(sys.argv[1],'png',[],[])
