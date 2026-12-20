/*
;    Project:       Open Vehicle Monitor System
;    Date:          November 2025
;
; Permission is hereby granted, free of charge, to any person obtaining a copy
; of this software and associated documentation files (the "Software"), to deal
; in the Software without restriction, including without limitation the rights
; to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
; copies of the Software, and to permit persons to whom the Software is
; furnished to do so, subject to the following conditions:
;
; The above copyright notice and this permission notice shall be included in
; all copies or substantial portions of the Software.
;
; THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
; IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
; FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
; AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
; LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
; OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
; THE SOFTWARE.
*/

#include "ovms_webserver.h"
#if defined(CONFIG_OVMS_COMP_SERVER) && defined(CONFIG_OVMS_COMP_SERVER_V2)
#include "ovms_server_v2.h"
#endif
#if defined(CONFIG_OVMS_COMP_SERVER) && defined(CONFIG_OVMS_COMP_SERVER_V3)
#include "ovms_server_v3.h"
#endif

#define _attr(text) (c.encode_html(text).c_str())
#define _html(text) (c.encode_html(text).c_str())

// Split a comma separated SSID list, trimming whitespace, first occurrence wins.
// Deliberately mirrors esp32wifi::ParsePriorityList() so the page orders and
// de-duplicates exactly the way the firmware will.
static void ParsePriorityCsv(const std::string& csv, std::vector<std::string>& list)
{
  list.clear();
  size_t start = 0;
  while (start <= csv.length()) {
    size_t comma = csv.find(',', start);
    if (comma == std::string::npos) comma = csv.length();
    std::string item = csv.substr(start, comma - start);
    size_t a = item.find_first_not_of(" \t");
    size_t b = item.find_last_not_of(" \t");
    if (a != std::string::npos) {
      item = item.substr(a, b - a + 1);
      bool dup = false;
      for (size_t i = 0; i < list.size(); i++) {
        if (list[i] == item) { dup = true; break; }
      }
      if (!dup)
        list.push_back(item);
    }
    start = comma + 1;
  }
}

static bool InList(const std::vector<std::string>& list, const std::string& s)
{
  for (size_t i = 0; i < list.size(); i++) {
    if (list[i] == s) return true;
  }
  return false;
}

// HTML for the two configuration states that make PriorityActive() false regardless of the
// priority list itself: a fixed client SSID, or a Wifi mode other than client/apclient. Empty
// when neither applies. Shared by OutputWifiPriority (GET and POST-error re-render) and
// UpdateWifiPriority (the save-time warnlist) so the wording lives in one place.
// Reads the *configured* (auto/*) values applied at boot, not the esp32wifi runtime state --
// e.g. a `wifi mode client` shell command can diverge from these until the next restart, so
// the wording says "configured" / "from the next restart" rather than asserting the feature
// is inactive right now.
static std::string PriorityInactiveWarning(PageContext_t& c)
{
  std::string html;
  std::string autossid = MyConfig.GetParamValue("auto", "wifi.ssid.client");
  std::string automode = MyConfig.GetParamValue("auto", "wifi.mode", "ap");
  if (!autossid.empty()) {
    html += "Priority networks will be inactive from the next restart: a fixed client SSID"
            " (<code>" + c.encode_html(autossid) + "</code>) is configured. Clear it on the"
            " <a href=\"/cfg/autostart\" target=\"#main\">Autostart configuration page</a>"
            " to enable scanning mode.";
  }
  if (automode != "client" && automode != "apclient") {
    if (!html.empty()) html += "<br>";
    html += "Priority networks will be inactive from the next restart: the configured Wifi"
            " mode is <code>" + c.encode_html(automode) + "</code>. Select client or access"
            " point + client mode on the <a href=\"/cfg/autostart\" target=\"#main\">Autostart"
            " configuration page</a>.";
  }
  return html;
}

/**
 * HandleCfgWifi: configure wifi networks (URL /cfg/wifi)
 */

void OvmsWebServer::HandleCfgWifi(PageEntry_t& p, PageContext_t& c)
{
  auto lock = MyConfig.Lock();
  bool cfg_bad_reconnect, cfg_reboot_no_ip, cfg_v2v3_check, cfg_modem_prefer_on, cfg_ap2client_enabled, cfg_ap2client_notify;
  float cfg_sq_good, cfg_sq_bad;
  int cfg_ap2client_timeout, cfg_flap_timeout;
  bool v2v3_default =
#if defined(CONFIG_OVMS_COMP_SERVER) && defined(CONFIG_OVMS_COMP_SERVER_V2)
    MyConfig.GetParamValueBool("auto", "server.v2", false) || (MyOvmsServerV2 != NULL) ||
#endif
#if defined(CONFIG_OVMS_COMP_SERVER) && defined(CONFIG_OVMS_COMP_SERVER_V3)
    MyConfig.GetParamValueBool("auto", "server.v3", false) || (MyOvmsServerV3 != NULL) ||
#endif
    false;

  if (c.method == "POST") {
    std::string warn, error;

    // process form submission:
    UpdateWifiTable(p, c, "ap", "wifi.ap", warn, error, 8);
    UpdateWifiTable(p, c, "client", "wifi.ssid", warn, error, 0);
    UpdateWifiPriority(p, c, warn, error);

    cfg_sq_good           = atof(c.getvar("cfg_sq_good").c_str());
    cfg_sq_bad            = atof(c.getvar("cfg_sq_bad").c_str());
    cfg_bad_reconnect     = (c.getvar("cfg_bad_reconnect") == "yes");
    cfg_reboot_no_ip      = (c.getvar("cfg_reboot_no_ip") == "yes");
    cfg_v2v3_check        = (c.getvar("cfg_v2v3_check") == "yes");
    cfg_modem_prefer_on   = (c.getvar("cfg_modem_prefer_on") == "yes");
    cfg_ap2client_timeout = atof((c.getvar("cfg_ap2client_timeout")).c_str());
    cfg_ap2client_enabled = (c.getvar("cfg_ap2client_enabled") == "yes");
    cfg_ap2client_notify  = (c.getvar("cfg_ap2client_notify") == "yes");
    cfg_flap_timeout      = atoi(c.getvar("cfg_flap_timeout").c_str());
    if (cfg_flap_timeout < 0) cfg_flap_timeout = 0;

    if (cfg_sq_bad >= cfg_sq_good) {
      error += "<li data-input=\"cfg_sq_bad\">'Bad' signal level must be lower than 'good' level.</li>";
    } else if (error == "") {
      if (cfg_sq_good == -87)
        MyConfig.DeleteInstance("network", "wifi.sq.good");
      else
        MyConfig.SetParamValueFloat("network", "wifi.sq.good", cfg_sq_good);
      if (cfg_sq_bad == -89)
        MyConfig.DeleteInstance("network", "wifi.sq.bad");
      else
        MyConfig.SetParamValueFloat("network", "wifi.sq.bad", cfg_sq_bad);
      if (!cfg_bad_reconnect)
        MyConfig.DeleteInstance("network", "wifi.bad.reconnect");
      else
        MyConfig.SetParamValueBool("network", "wifi.bad.reconnect", cfg_bad_reconnect);
      if (!cfg_reboot_no_ip)
        MyConfig.DeleteInstance("network", "reboot.no.ip");
      else
        MyConfig.SetParamValueBool("network", "reboot.no.ip", cfg_reboot_no_ip);
      MyConfig.SetParamValueBool("network", "conncheck.v2v3", cfg_v2v3_check);
      if (!cfg_modem_prefer_on)
        MyConfig.DeleteInstance("network", "modem.prefer.on");
      else
        MyConfig.SetParamValueBool("network", "modem.prefer.on", cfg_modem_prefer_on);
      if (cfg_ap2client_timeout == 30)    // default is 30 minutes
        MyConfig.DeleteInstance("network", "wifi.ap2client.timeout");
      else
        MyConfig.SetParamValueInt("network", "wifi.ap2client.timeout", cfg_ap2client_timeout);
      if (!cfg_ap2client_enabled)         // default is disabled
        MyConfig.DeleteInstance("network", "wifi.ap2client.enable");
      else
        MyConfig.SetParamValueBool("network", "wifi.ap2client.enable", cfg_ap2client_enabled);
      if (!cfg_ap2client_notify)          // default is disabled
        MyConfig.DeleteInstance("network", "wifi.ap2client.notify");
      else
        MyConfig.SetParamValueBool("network", "wifi.ap2client.notify", cfg_ap2client_notify);
      if (cfg_flap_timeout == 0)          // default is 0 (disabled)
        MyConfig.DeleteInstance("network", "wifi.flap.timeout");
      else
        MyConfig.SetParamValueInt("network", "wifi.flap.timeout", cfg_flap_timeout);
    }

    if (error == "") {
      c.head(200);
      c.alert("success", "<p class=\"lead\">Wifi configuration saved.</p>");
      if (warn != "") {
        warn = "<p class=\"lead\">Warning:</p><ul class=\"warnlist\">" + warn + "</ul>";
        c.alert("warning", warn.c_str());
      }
      OutputHome(p, c);
      c.done();
      return;
    }

    // output error, return to form:
    error = "<p class=\"lead\">Error!</p><ul class=\"errorlist\">" + error + "</ul>";
    c.head(400);
    c.alert("danger", error.c_str());
  }
  else {
    cfg_sq_good             = MyConfig.GetParamValueFloat("network", "wifi.sq.good", -87);
    cfg_sq_bad              = MyConfig.GetParamValueFloat("network", "wifi.sq.bad", -89);
    cfg_bad_reconnect       = MyConfig.GetParamValueBool("network", "wifi.bad.reconnect", false);
    cfg_reboot_no_ip        = MyConfig.GetParamValueBool("network", "reboot.no.ip", false);
    cfg_v2v3_check          = MyConfig.GetParamValueBool("network", "conncheck.v2v3", v2v3_default);
    cfg_modem_prefer_on     = MyConfig.GetParamValueBool("network", "modem.prefer.on", false);
    cfg_ap2client_timeout   = MyConfig.GetParamValueInt("network", "wifi.ap2client.timeout", 30);
    cfg_ap2client_enabled   = MyConfig.GetParamValueBool("network", "wifi.ap2client.enable", false);
    cfg_ap2client_notify    = MyConfig.GetParamValueBool("network", "wifi.ap2client.notify", false);
    cfg_flap_timeout        = MyConfig.GetParamValueInt("network", "wifi.flap.timeout", 0);
    c.head(200);
  }

  // generate form:
  c.panel_start("primary", "Wifi configuration");
  c.printf(
    "<form class=\"form-horizontal\" method=\"post\" action=\"%s\" target=\"#main\">"
    , _attr(p.uri));

  c.fieldset_start("Access point networks");
  OutputWifiTable(p, c, "ap", "wifi.ap", MyConfig.GetParamValue("auto", "wifi.ssid.ap", "OVMS"));
  c.fieldset_end();

  c.fieldset_start("Wifi »Access point + client« mode timeout");
  c.input_checkbox("Enable Wifi »Access point + client« mode timeout", "cfg_ap2client_enabled", cfg_ap2client_enabled,
    "<p>Enable = Switch from Wifi AP+client to client only mode when no stations were connected to the AP for the given timeout.</p>");
  c.input_slider("Timeout", "cfg_ap2client_timeout", 3, "min", -1, cfg_ap2client_timeout, 30, 1, 120, 1); 
  c.input_checkbox("Send notification on AP+client mode timeout", "cfg_ap2client_notify", cfg_ap2client_notify);
  c.print(
    "<div class=\"form-group\"><div class=\"col-sm-12\"><div class=\"help-block\">"
      "<p>Shutting down the module's Wifi access point reduces power consumption (see <a target=\"_blank\""
      " href=\"https://docs.openvehicles.com/en/latest/userguide/warnings.html#average-power-usage\">User Guide</a>)"
      " and frees bandwidth for standard (client) connections.</p>"
      "<p>Note: switching the mode implies a client reconnect. To re-enable the AP after a timeout, issue shell command"
      " <kbd>wifi mode apclient</kbd> or <kbd>wifi restart</kbd>, or reboot/restart the module.</p>"
    "</div></div></div>");
  c.fieldset_end();

  c.fieldset_start("Wifi client networks");
  OutputWifiTable(p, c, "client", "wifi.ssid", MyConfig.GetParamValue("auto", "wifi.ssid.client"));
  c.print(
    "<div class=\"form-group\"><div class=\"col-sm-12\"><div class=\"help-block\">"
      "<p>Hint: For open networks without a password, enter <code>-</code> or <code>OPEN</code> as the passphrase."
      " Leave <em>Custom MAC</em> empty to use the default hardware MAC address for that network.</p>"
    "</div></div></div>");
  c.fieldset_end();

  c.fieldset_start("Wifi priority networks");
  OutputWifiPriority(p, c);
  c.fieldset_end();

  c.fieldset_start("Wifi client options");
  c.input_slider("Good signal level", "cfg_sq_good", 3, "dBm", -1, cfg_sq_good, -87.0, -128.0, 0.0, 0.1,
    "<p>Threshold for usable wifi signal strength</p>");
  c.input_slider("Bad signal level", "cfg_sq_bad", 3, "dBm", -1, cfg_sq_bad, -89.0, -128.0, 0.0, 0.1,
    "<p>Threshold for unusable wifi signal strength</p>");
  c.input_slider("Flapping timeout", "cfg_flap_timeout", 3, "min", -1, cfg_flap_timeout, 0, 0, 60, 1,
    "<p>Pause reconnecting to the same Wifi station for the given time after a bad-signal disconnect"
    " while cellular modem is active (0 = disabled, default 0 min).</p>");
  c.input_checkbox("Immediate disconnect/reconnect", "cfg_bad_reconnect", cfg_bad_reconnect,
    "<p>Check to immediately look for better access points when signal level gets bad."
    " Default is to stay with the current AP as long as possible.</p>");
  c.input_checkbox("Reboot when no IP is aquired after 5 minutes with a good connection", "cfg_reboot_no_ip", cfg_reboot_no_ip,
    "<p>Reboot device when there is good signal but the connection fails to obtain an IP address after 5 minutes."
    " Takes into consideration both wifi and cellular connections.</p>");
  c.input_checkbox("V2/V3 connection check", "cfg_v2v3_check", cfg_v2v3_check,
    "<p>Require active OVMS V2/V3 server connection (if enabled) to consider the network connection online."
    " Takes into consideration both wifi and cellular connections.</p>");
  c.input_checkbox("Prefer cellular modem when vehicle is on", "cfg_modem_prefer_on", cfg_modem_prefer_on,
    "<p>Prioritize cellular modem over Wifi when the vehicle is turned on (v.e.on = yes).</p>");
  c.fieldset_end();

  c.print(
    "<hr>"
    "<button type=\"submit\" class=\"btn btn-default center-block\">Save</button>"
    "</form>"
    "<style>\n"
    ".table>tbody>tr.active>td, .table>tbody>tr.active:hover>td {\n"
      "background-color: #bed2e3;\n"
      "cursor: pointer;\n"
    "}\n"
    ".night .table>tbody>tr.active>td {\n"
      "background-color: #293746;\n"
      "cursor: pointer;\n"
    "}\n"
    "</style>\n"
    "<script>"
    "function delRow(el){"
      "$(el).parent().parent().remove();"
    "}"
    "function addRow(el){"
      "var counter = $(el).parents('table').first().prev();"
      "var pfx = counter.attr(\"name\");"
      "var nr = Number(counter.val()) + 1;"
      "var row = $('"
          "<tr>"
            "<td><button type=\"button\" class=\"btn btn-danger\" onclick=\"delRow(this)\"><strong>✖</strong></button></td>"
            "' + ((pfx == 'client') ? '"
              "<td><div class=\"input-group\">"
                "<input type=\"text\" class=\"form-control\" name=\"' + pfx + '_ssid_' + nr + '\" placeholder=\"SSID\""
                " id=\"' + pfx + '_ssid_' + nr + '\" autocomplete=\"section-wifi-' + pfx + ' username\">"
                "<div class=\"input-group-btn\">"
                  "<button type=\"button\" class=\"btn btn-default action-wifiscan\" data-target=\"#' + pfx + '_ssid_' + nr + '\">"
                    "<span class=\"hidden-xs\">Select</span><span class=\"hidden-sm hidden-md hidden-lg\">⊙</span>"
                  "</button>"
                "</div></div></td>"
              "<td><input type=\"password\" class=\"form-control\" name=\"' + pfx + '_pass_' + nr + '\" placeholder=\"Passphrase\""
                " autocomplete=\"section-wifi-' + pfx + ' current-password\"></td>"
              "<td><input type=\"text\" class=\"form-control\" name=\"' + pfx + '_mac_' + nr + '\" placeholder=\"Hardware MAC (aa:bb:cc:dd:ee:ff)\"></td>"
            "' : '"
              "<td><input type=\"text\" class=\"form-control\" name=\"' + pfx + '_ssid_' + nr + '\" placeholder=\"SSID\""
                " autocomplete=\"section-wifi-' + pfx + ' username\"></td>"
              "<td><input type=\"password\" class=\"form-control\" name=\"' + pfx + '_pass_' + nr + '\" placeholder=\"Passphrase\""
                " autocomplete=\"section-wifi-' + pfx + ' current-password\"></td>"
            "') + '"
          "</tr>"
        "');"
      "$(el).parent().parent().before(row).prev().find(\"input\").first().focus();"
      "counter.val(nr);"
    "}"
    "$('#panel-wifi-configuration').on('click', '.action-wifiscan', function(){\n"
      "var tgt = $(this).data(\"target\");\n"
      "var $tgt = $(tgt);\n"
      "var ssid_sel = \"\";\n"
      "var $dlg = $('<div id=\"wifiscan-dialog\" />').dialog({\n"
        "size: 'lg',\n"
        "title: 'Select Wifi Network',\n"
        "body:\n"
          "'<p id=\"wifiscan-info\">Scanning, please wait…</p>'+\n"
          "'<table id=\"wifiscan-list\" class=\"table table-condensed table-border table-striped table-hover\">'+\n"
          "'<thead><tr>'+\n"
            "'<th class=\"col-xs-4\">AP SSID</th>'+\n"
            "'<th class=\"col-xs-4 hidden-xs\">MAC Address</th>'+\n"
            "'<th class=\"col-xs-1 text-center\">Chan</th>'+\n"
            "'<th class=\"col-xs-1 text-center\">RSSI</th>'+\n"
            "'<th class=\"col-xs-2 hidden-xs\">Auth</th>'+\n"
          "'</tr></thead><tbody/></table>',\n"
        "buttons: [\n"
          "{ label: 'Cancel' },\n"
          "{ label: 'Select', btnClass: 'primary', action: function(input) { $tgt.val(ssid_sel); } },\n"
        "],\n"
      "});\n"
      "var $tb = $dlg.find('#wifiscan-list > tbody'), $info = $dlg.find('#wifiscan-info');\n"
      "$tb.on(\"click\", \"tr\", function(ev) {\n"
        "var $tr = $(this);\n"
        "$tr.addClass(\"active\").siblings().removeClass(\"active\");\n"
        "ssid_sel = $tr.children().first().text();\n"
        "if (ssid_sel == '<HIDDEN>') ssid_sel = '';\n"
      "}).on(\"dblclick\", \"tr\", function(ev) {\n"
        "$dlg.modal(\"hide\");\n"
        "$tgt.val(ssid_sel);\n"
      "});\n"
      "$dlg.addClass(\"loading\");\n"
      "loadcmd(\"wifi scan -j\").then(function(output) {\n"
        "$dlg.removeClass(\"loading\");\n"
        "var res = JSON.parse(output);\n"
        "if (res.error) {\n"
          "$info.text(res.error);\n"
        "} else if (res.list.length == 0) {\n"
          "$info.text(\"Sorry, no networks found.\");\n"
        "} else {\n"
          "var i, ap;\n"
          "$info.text(\"Available networks sorted by signal strength:\");\n"
          "for (i = 0; i < res.list.length; i++) {\n"
            "ap = res.list[i];\n"
            "$('<tr><td>'+encode_html(ap.ssid)+'</td><td class=\"hidden-xs\">'+ap.bssid+\n"
              "'</td><td class=\"text-center\">'+ap.chan+'</td><td class=\"text-center\">'+ap.rssi+\n"
              "'</td><td class=\"hidden-xs\">'+ap.auth+'</td></tr>').appendTo($tb);\n"
          "}\n"
        "}\n"
      "});\n"
    "});\n"
    "</script>");

  c.panel_end(
    "<p>Note: set the Wifi mode and default networks on the"
    " <a href=\"/cfg/autostart\" target=\"#main\">Autostart configuration page</a>.</p>");
  c.done();
}

void OvmsWebServer::OutputWifiTable(PageEntry_t& p, PageContext_t& c, const std::string prefix, const std::string paramname, const std::string autostart_ssid)
{
  auto lock = MyConfig.Lock();
  OvmsConfigParam* param = MyConfig.CachedParam(paramname);
  int pos = 0, pos_autostart = 0, max;
  char buf[50];
  std::string ssid, pass, mac;

  if (c.method == "POST") {
    max = atoi(c.getvar(prefix.c_str()).c_str());
    sprintf(buf, "%s_autostart", prefix.c_str());
    pos_autostart = atoi(c.getvar(buf).c_str());
  }
  else {
    max = param->m_instances.size();
  }

  if (prefix == "client") {
    c.printf(
      "<div class=\"table-responsive\">"
        "<input type=\"hidden\" name=\"%s\" value=\"%d\">"
        "<table class=\"table\">"
          "<thead>"
            "<tr>"
              "<th width=\"10%%\"></th>"
              "<th width=\"35%%\">SSID</th>"
              "<th width=\"30%%\">Passphrase</th>"
              "<th width=\"25%%\">Custom MAC</th>"
            "</tr>"
          "</thead>"
          "<tbody>"
      , _attr(prefix), max);
  } else {
    c.printf(
      "<div class=\"table-responsive\">"
        "<input type=\"hidden\" name=\"%s\" value=\"%d\">"
        "<table class=\"table\">"
          "<thead>"
            "<tr>"
              "<th width=\"10%%\"></th>"
              "<th width=\"45%%\">SSID</th>"
              "<th width=\"45%%\">Passphrase</th>"
            "</tr>"
          "</thead>"
          "<tbody>"
      , _attr(prefix), max);
  }

  auto gen_row = [&c,&pos,&pos_autostart,&prefix,&ssid,&mac]() {
    if (prefix == "client") {
      // client entry: add network scanner/selector and custom MAC
      c.printf(
          "<tr>"
            "<td><button type=\"button\" class=\"btn btn-danger\" onclick=\"delRow(this)\" %s><strong>✖</strong></button></td>"
            "<td><div class=\"input-group\">"
              "<input type=\"text\" class=\"form-control\" name=\"%s_ssid_%d\" placeholder=\"SSID\" value=\"%s\""
              " id=\"%s_ssid_%d\" autocomplete=\"section-wifi-%s username\">"
              "<div class=\"input-group-btn\">"
                "<button type=\"button\" class=\"btn btn-default action-wifiscan\" data-target=\"#%s_ssid_%d\">"
                  "<span class=\"hidden-xs\">Select</span><span class=\"hidden-sm hidden-md hidden-lg\">⊙</span>"
                "</button>"
              "</div></div></td>"
            "<td><input type=\"password\" class=\"form-control\" name=\"%s_pass_%d\" placeholder=\"no change\"></td>"
            "<td><input type=\"text\" class=\"form-control\" name=\"%s_mac_%d\" placeholder=\"Hardware MAC (aa:bb:cc:dd:ee:ff)\" value=\"%s\"></td>"
          "</tr>"
      , (pos == pos_autostart) ? "disabled title=\"Current autostart network\"" : ""
      , _attr(prefix), pos, _attr(ssid)
      , _attr(prefix), pos, _attr(prefix)
      , _attr(prefix), pos
      , _attr(prefix), pos
      , _attr(prefix), pos, _attr(mac));
    } else {
      // ap entry:
      c.printf(
          "<tr>"
            "<td><button type=\"button\" class=\"btn btn-danger\" onclick=\"delRow(this)\" %s><strong>✖</strong></button></td>"
            "<td><input type=\"text\" class=\"form-control\" name=\"%s_ssid_%d\" value=\"%s\" autocomplete=\"section-wifi-%s username\"></td>"
            "<td><input type=\"password\" class=\"form-control\" name=\"%s_pass_%d\" placeholder=\"no change\"></td>"
          "</tr>"
      , (pos == pos_autostart) ? "disabled title=\"Current autostart network\"" : ""
      , _attr(prefix), pos, _attr(ssid), _attr(prefix)
      , _attr(prefix), pos);
    }
  };

  if (c.method == "POST") {
    for (pos = 1; pos <= max; pos++) {
      sprintf(buf, "%s_ssid_%d", prefix.c_str(), pos);
      ssid = c.getvar(buf);
      if (prefix == "client") {
        sprintf(buf, "%s_mac_%d", prefix.c_str(), pos);
        mac = c.getvar(buf);
      }
      gen_row();
    }
  }
  else {
    for (auto const& kv : param->m_instances) {
      ssid = kv.first;
      if (endsWith(ssid, ".ovms.staticip") || endsWith(ssid, ".ovms.mac"))
        continue;
      pos++;
      if (ssid == autostart_ssid)
        pos_autostart = pos;
      if (prefix == "client")
        mac = param->GetValue(ssid + ".ovms.mac");
      gen_row();
    }
  }

  c.printf(
          "<tr>"
            "<td><button type=\"button\" class=\"btn btn-success\" onclick=\"addRow(this)\"><strong>✚</strong></button></td>"
            "<td></td>"
            "<td></td>"
            "%s"
          "</tr>"
        "</tbody>"
      "</table>"
    , (prefix == "client") ? "<td></td>" : "");
  c.printf(
      "<input type=\"hidden\" name=\"%s_autostart\" value=\"%d\">"
    "</div>"
    , _attr(prefix), pos_autostart);
}

void OvmsWebServer::UpdateWifiTable(PageEntry_t& p, PageContext_t& c, const std::string prefix, const std::string paramname,
  std::string& warn, std::string& error, int pass_minlen)
{
  auto lock = MyConfig.Lock();
  OvmsConfigParam* param = MyConfig.CachedParam(paramname);
  int i, max, pos_autostart;
  std::string ssid, pass, ssid_autostart;
  char buf[50];
  ConfigParamMap newmap;

  max = atoi(c.getvar(prefix.c_str()).c_str());
  sprintf(buf, "%s_autostart", prefix.c_str());
  pos_autostart = atoi(c.getvar(buf).c_str());

  for (i = 1; i <= max; i++) {
    sprintf(buf, "%s_ssid_%d", prefix.c_str(), i);
    ssid = c.getvar(buf);
    if (ssid == "") {
      if (i == pos_autostart)
        error += "<li>Autostart SSID may not be empty</li>";
      continue;
    }
    sprintf(buf, "%s_pass_%d", prefix.c_str(), i);
    pass = c.getvar(buf);
    if (pass == "")
      pass = param->GetValue(ssid);
    if (pass == "") {
      if (i == pos_autostart)
        error += "<li>Autostart SSID <code>" + c.encode_html(ssid) + "</code> has no password</li>";
      else
        warn += "<li>SSID <code>" + c.encode_html(ssid) + "</code> has no password</li>";
    }
    else if (pass.length() < pass_minlen) {
      sprintf(buf, "%d", pass_minlen);
      error += "<li>SSID <code>" + c.encode_html(ssid) + "</code>: password is too short (min " + buf + " chars)</li>";
    }
    newmap[ssid] = pass;
    if (param->IsDefined(ssid + ".ovms.staticip"))
      newmap[ssid + ".ovms.staticip"] = param->GetValue(ssid + ".ovms.staticip");
    if (prefix == "client") {
      sprintf(buf, "%s_mac_%d", prefix.c_str(), i);
      std::string mac = c.getvar(buf);
      if (!mac.empty()) {
        uint8_t custom_mac[6];
        char tail = 0;
        if (sscanf(mac.c_str(), "%2hhx:%2hhx:%2hhx:%2hhx:%2hhx:%2hhx%c",
                   &custom_mac[0], &custom_mac[1], &custom_mac[2],
                   &custom_mac[3], &custom_mac[4], &custom_mac[5], &tail) != 6) {
          error += "<li>SSID <code>" + ssid + "</code>: MAC address must be in format <code>aa:bb:cc:dd:ee:ff</code></li>";
        } else if (custom_mac[0] & 0x01) {
          error += "<li>SSID <code>" + ssid + "</code>: MAC address must be unicast (first byte must be even, e.g. <code>02:...</code>)</li>";
        } else {
          newmap[ssid + ".ovms.mac"] = mac;
        }
      }
    }
    if (i == pos_autostart)
      ssid_autostart = ssid;
  }

  if (error == "") {
    // save new map:
    param->SetMap(newmap);

    // set new autostart ssid:
    if (ssid_autostart != "")
      MyConfig.SetParamValue("auto", "wifi.ssid." + prefix, ssid_autostart);
  }
}

void OvmsWebServer::OutputWifiPriority(PageEntry_t& p, PageContext_t& c)
{
  auto lock = MyConfig.Lock();
  bool enable;
  int interval;
  std::string csv;

  if (c.method == "POST") {
    enable   = (c.getvar("cfg_priority_enable") == "yes");
    interval = atoi(c.getvar("cfg_priority_interval").c_str());
    csv      = c.getvar("cfg_priority");
  }
  else {
    enable   = MyConfig.GetParamValueBool("network", "wifi.priority.enable", false);
    interval = MyConfig.GetParamValueInt("network", "wifi.priority.interval", 60);
    csv      = MyConfig.GetParamValue("network", "wifi.priority", "");
  }

  c.input_checkbox("Enable priority networks", "cfg_priority_enable", enable,
    "<p>Prefer known networks in the order listed below. While connected to a lower ranked"
    " network the module periodically rescans and upgrades to a higher ranked one when it is"
    " in range with a good signal.</p>");

  std::string inactive_warn = PriorityInactiveWarning(c);
  if (!inactive_warn.empty()) {
    c.print(
      "<div class=\"form-group\"><div class=\"col-sm-12\"><div class=\"help-block text-warning\">"
      + inactive_warn +
      "</div></div></div>");
  }

  OvmsConfigParam* ssidparam = MyConfig.CachedParam("wifi.ssid");
  std::vector<std::string> prio;
  ParsePriorityCsv(csv, prio);

  c.print(
    "<div class=\"table-responsive\">"
      "<table class=\"table table-condensed\" id=\"prio-table\">"
        "<thead>"
          "<tr>"
            "<th width=\"10%\">Use</th>"
            "<th width=\"12%\">Rank</th>"
            "<th width=\"52%\">Network</th>"
            "<th width=\"26%\">Order</th>"
          "</tr>"
        "</thead>"
        "<tbody>");

  auto gen_row = [&c](const std::string& ssid, bool checked, bool haspass) {
    // a comma-bearing SSID can't be represented in the CSV priority list (it's the
    // delimiter), so keep it unticked and prevent it from being ticked:
    bool has_comma = ssid.find(',') != std::string::npos;
    c.printf(
          "<tr data-ssid=\"%s\">"
            "<td><input type=\"checkbox\" class=\"prio-use\"%s%s></td>"
            "<td class=\"prio-rank\"></td>"
            "<td>%s%s%s</td>"
            "<td>"
              "<button type=\"button\" class=\"btn btn-default btn-xs prio-up\"><strong>&#9650;</strong></button> "
              "<button type=\"button\" class=\"btn btn-default btn-xs prio-down\"><strong>&#9660;</strong></button>"
            "</td>"
          "</tr>"
      , _attr(ssid)
      , (checked && !has_comma) ? " checked" : ""
      , has_comma ? " disabled" : ""
      , _html(ssid)
      , haspass ? "" : " <span class=\"text-warning\">(no saved password)</span>"
      , has_comma ? " <span class=\"text-warning\">(cannot be prioritised: SSID contains a comma)</span>" : "");
  };

  // listed networks first, in priority order:
  for (size_t i = 0; i < prio.size(); i++)
    gen_row(prio[i], true, !ssidparam->GetValue(prio[i]).empty());

  // then saved networks that are not on the list, alphabetically (map order):
  for (auto const& kv : ssidparam->m_instances) {
    if (endsWith(kv.first, ".ovms.staticip"))
      continue;
    if (InList(prio, kv.first))
      continue;
    gen_row(kv.first, false, !kv.second.empty());
  }

  c.printf(
        "</tbody>"
      "</table>"
    "</div>"
    "<input type=\"hidden\" name=\"cfg_priority\" id=\"cfg_priority\" value=\"%s\">"
    , _attr(csv));

  c.print(
    "<script>"
    "(function(){"
      "var $t = $('#prio-table');"
      "function refresh(){"
        "var csv = [];"
        "$t.find('tbody > tr').each(function(){"
          "var $tr = $(this);"
          "if ($tr.find('.prio-use').prop('checked')) {"
            "csv.push($tr.attr('data-ssid'));"
            "$tr.find('.prio-rank').text(csv.length);"
          "} else {"
            "$tr.find('.prio-rank').text('—');"
          "}"
        "});"
        "$('#cfg_priority').val(csv.join(','));"
      "}"
      "$t.on('click', '.prio-up', function(){"
        "var $tr = $(this).closest('tr'), $prev = $tr.prev();"
        "if ($prev.length) { $tr.insertBefore($prev); refresh(); }"
      "});"
      "$t.on('click', '.prio-down', function(){"
        "var $tr = $(this).closest('tr'), $next = $tr.next();"
        "if ($next.length) { $tr.insertAfter($next); refresh(); }"
      "});"
      "$t.on('change', '.prio-use', refresh);"
      "refresh();"
    "})();"
    "</script>");

  c.input_slider("Upgrade-scan interval", "cfg_priority_interval", 3, "s", -1,
    interval, 60, 10, 600, 1,
    "<p>How often to rescan for a higher ranked network while connected to a lower ranked"
    " one. Minimum 10 seconds.</p>");
}

void OvmsWebServer::UpdateWifiPriority(PageEntry_t& p, PageContext_t& c,
  std::string& warn, std::string& error)
{
  auto lock = MyConfig.Lock();
  OvmsConfigParam* ssidparam = MyConfig.CachedParam("wifi.ssid");

  bool enable  = (c.getvar("cfg_priority_enable") == "yes");
  int interval = atoi(c.getvar("cfg_priority_interval").c_str());
  std::string csv = c.getvar("cfg_priority");
  std::vector<std::string> prio;
  ParsePriorityCsv(csv, prio);

  if (interval < 10)
    error += "<li data-input=\"cfg_priority_interval\">Upgrade-scan interval must be at least 10 seconds</li>";
  if (enable && prio.empty())
    error += "<li data-input=\"cfg_priority\">Enable priority networks: select at least one network</li>";
  if (error != "")
    return;

  // listed but no stored credential -> SelectPriorityAP() will skip it:
  for (size_t i = 0; i < prio.size(); i++) {
    if (ssidparam->GetValue(prio[i]).empty()) {
      warn += "<li>Priority network <code>" + c.encode_html(prio[i])
            + "</code> has no saved password and will be skipped</li>";
    }
  }

  if (enable) {
    // saved but unlisted -> never joined while priority is on. Aggregated into one
    // message on purpose: one warning per network trains the user to ignore the block.
    std::string unlisted;
    int n = 0;
    for (auto const& kv : ssidparam->m_instances) {
      if (endsWith(kv.first, ".ovms.staticip"))
        continue;
      if (InList(prio, kv.first))
        continue;
      if (n++) unlisted += ", ";
      unlisted += "<code>" + c.encode_html(kv.first) + "</code>";
    }
    if (n) {
      warn += "<li>While priority networks are enabled only listed networks are joined."
              " These saved networks will be ignored: " + unlisted + "</li>";
    }

    // conditions that make PriorityActive() false regardless of the list:
    std::string inactive_warn = PriorityInactiveWarning(c);
    if (!inactive_warn.empty())
      warn += "<li>" + inactive_warn + "</li>";
  }

  if (!enable)
    MyConfig.DeleteInstance("network", "wifi.priority.enable");
  else
    MyConfig.SetParamValueBool("network", "wifi.priority.enable", enable);
  if (prio.empty()) {
    MyConfig.DeleteInstance("network", "wifi.priority");
  }
  else {
    std::string out;
    for (size_t i = 0; i < prio.size(); i++) {
      if (i) out += ",";
      out += prio[i];
    }
    MyConfig.SetParamValue("network", "wifi.priority", out);
  }
  if (interval == 60)
    MyConfig.DeleteInstance("network", "wifi.priority.interval");
  else
    MyConfig.SetParamValueInt("network", "wifi.priority.interval", interval);
}
