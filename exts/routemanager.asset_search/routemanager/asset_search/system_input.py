"""使用系统 Python/GTK 的输入法上下文，避免 Kit 内嵌控件吞掉拼音预编辑。"""
import os
import sys


def main():
    import gi
    gi.require_version("Gtk", "3.0")
    from gi.repository import Gio, GLib

    # 部分桌面仍导出 fcitx5，但登录会话运行的是搜狗依赖的 Fcitx 4。
    # 仅在这个子进程修正 XIM，不动桌面或 Isaac 的输入法配置。
    if os.environ.get("DISPLAY") and os.environ.get("GTK_IM_MODULE") == "fcitx5":
        try:
            bus = Gio.bus_get_sync(Gio.BusType.SESSION, None)
            def running(name):
                return bus.call_sync("org.freedesktop.DBus", "/org/freedesktop/DBus",
                                     "org.freedesktop.DBus", "NameHasOwner", GLib.Variant("(s)", (name,)),
                                     GLib.VariantType.new("(b)"), Gio.DBusCallFlags.NONE, 1000, None).unpack()[0]
            if running("org.fcitx.Fcitx") and not running("org.fcitx.Fcitx5"):
                os.environ.update(GTK_IM_MODULE="xim", XMODIFIERS="@im=fcitx", GDK_BACKEND="x11")
        except GLib.Error:
            pass

    from gi.repository import Gtk
    dialog = Gtk.Dialog(title="中文资产搜索 · 输入搜索词")
    dialog.set_default_size(420, 100)
    dialog.set_keep_above(True)
    dialog.add_button("取消", Gtk.ResponseType.CANCEL)
    dialog.add_button("搜索", Gtk.ResponseType.OK)
    dialog.set_default_response(Gtk.ResponseType.OK)
    content = dialog.get_content_area()
    content.set_border_width(12)
    entry = Gtk.Entry()
    entry.set_text(sys.argv[1] if len(sys.argv) > 1 else "")
    entry.set_placeholder_text("例如：智元机器人、示波器")
    entry.set_activates_default(True)
    content.add(entry)
    dialog.show_all()
    entry.grab_focus()
    entry.select_region(0, -1)
    dialog.present()
    response = dialog.run()
    text = entry.get_text()
    dialog.destroy()
    if response == Gtk.ResponseType.OK:
        sys.stdout.buffer.write(text.encode("utf-8"))
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
