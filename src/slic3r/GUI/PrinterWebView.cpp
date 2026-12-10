#include "PrinterWebView.hpp"

#include "PrinterWebViewHandler.hpp"
#include "I18N.hpp"
#include "GUI.hpp"
#include "PhysicalPrinterDialog.hpp"

#include "slic3r/GUI/PrinterWebView.hpp"
#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/MainFrame.hpp"
#include <slic3r/GUI/Widgets/WebView.hpp>
#include <slic3r/GUI/Widgets/WebViewHostDialog.hpp>

#include "libslic3r_version.h"
#include <libslic3r/PrintConfig.hpp>
#include "libslic3r/Utils.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "slic3r/Utils/Http.hpp"

#include <boost/log/trivial.hpp>
#include <boost/filesystem/path.hpp>

#include <nlohmann/json.hpp>

#include <wx/event.h>
#include <wx/panel.h>
#include <wx/gdicmn.h>
#include <wx/log.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/timer.h>
#include <wx/uri.h>
#include <wx/string.h>
#include <wx/toolbar.h>
#include <wx/utils.h>
#include <wx/webview.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include <utility>

class wxWindow;

#ifdef __linux__
#include <webkit2/webkit2.h>
#endif

namespace Slic3r {
namespace GUI {

#ifdef __linux__
// Workaround for #7210: WebKitGTK crashes on vue-resize's hidden <object> probe used by
// older Fluidd/Mainsail pages. Swap that <object> for a <div> shim at appendChild time
// and bridge resize events through a fake contentDocument.defaultView so vue-resize keeps
// working. Workaround proposed by @VittC.
static void inject_vue_resize_workaround(wxWebView *webView)
{
    webView->AddUserScript(
        "(function() {"
        "  'use strict';"
        "  function isVueResizeObject(el) {"
        "    return el && el.tagName === 'OBJECT'"
        "        && el.type === 'text/html'"
        "        && el.getAttribute('aria-hidden') === 'true'"
        "        && el.getAttribute('tabindex') === '-1';"
        "  }"
        "  function isResizeObserverParent(p) {"
        "    return p && p.classList && p.classList.contains('resize-observer');"
        "  }"
        "  function makeShim(orig, parentForRO) {"
        "    var shim = document.createElement('div');"
        "    shim.setAttribute('aria-hidden', 'true');"
        "    shim.setAttribute('tabindex', '-1');"
        "    shim.style.display = 'none';"
        "    var fakeWin = document.createElement('div');"
        "    var ro = null;"
        "    var origRemoveEL = fakeWin.removeEventListener.bind(fakeWin);"
        "    fakeWin.removeEventListener = function(type, fn, opts) {"
        "      origRemoveEL(type, fn, opts);"
        "      if (type === 'resize' && ro) { ro.disconnect(); ro = null; }"
        "    };"
        "    Object.defineProperty(shim, 'contentDocument', {"
        "      configurable: true,"
        "      get: function() { return { defaultView: fakeWin }; }"
        "    });"
        "    Object.defineProperty(shim, 'contentWindow', {"
        "      configurable: true,"
        "      get: function() { return fakeWin; }"
        "    });"
        "    if (typeof orig.onload === 'function') { shim.onload = orig.onload; }"
        "    queueMicrotask(function() {"
        "      if (parentForRO && typeof ResizeObserver !== 'undefined') {"
        "        ro = new ResizeObserver(function() {"
        "          fakeWin.dispatchEvent(new Event('resize'));"
        "        });"
        "        ro.observe(parentForRO);"
        "      }"
        "      if (typeof shim.onload === 'function') {"
        "        try { shim.onload(new Event('load')); } catch (e) {}"
        "      }"
        "      shim.dispatchEvent(new Event('load'));"
        "    });"
        "    return shim;"
        "  }"
        "  var origAppend = Node.prototype.appendChild;"
        "  Node.prototype.appendChild = function(child) {"
        "    if (isResizeObserverParent(this) && isVueResizeObject(child)) {"
        "      return origAppend.call(this, makeShim(child, this));"
        "    }"
        "    return origAppend.call(this, child);"
        "  };"
        "  var origInsertBefore = Node.prototype.insertBefore;"
        "  Node.prototype.insertBefore = function(child, ref) {"
        "    if (isResizeObserverParent(this) && isVueResizeObject(child)) {"
        "      return origInsertBefore.call(this, makeShim(child, this), ref);"
        "    }"
        "    return origInsertBefore.call(this, child, ref);"
        "  };"
        "  console.log('[vr-fix] vue-resize WebKitGTK patch active');"
        "})();",
        wxWEBVIEW_INJECT_AT_DOCUMENT_START
    );
}
#endif


namespace {

using PauseClock = std::chrono::steady_clock;
using json = nlohmann::json;
constexpr size_t pause_max_file_size = 64 * 1024 * 1024;

struct PauseConnection {
    std::string url, key, ca_file;
    PrintHostType type;
    bool operator==(const PauseConnection &other) const {
        return url == other.url && key == other.key && ca_file == other.ca_file && type == other.type;
    }
};

struct ScheduledPause {
    size_t offset;
    unsigned layer;
};

struct PauseJob {
    std::string file;
    size_t size, position;
    int64_t revision;
    double remaining_seconds;
    bool paused;
    bool moonraker;
};

struct PauseSchedule {
    std::string file;
    size_t size;
    int64_t revision;
    bool moonraker;
    PauseClock::time_point retry{};
    std::vector<ScheduledPause> pauses;
};

struct PauseReading {
    std::shared_ptr<const PauseSchedule> schedule;
    std::optional<ScheduledPause> next;
    std::optional<int> minutes;
    size_t position{0};
};

static std::string pause_http_get(const PauseConnection &connection, const std::string &path, size_t limit)
{
    std::string result;
    auto request = Http::get(connection.url + path);
    request.timeout_connect(2).timeout_max(limit == pause_max_file_size ? 8 : 3)
        .size_limit(limit).follow_redirects(false).tls_verify(true);
    if (!connection.key.empty())
        request.header("X-Api-Key", connection.key);
    if (!connection.ca_file.empty())
        request.ca_file(connection.ca_file);
    request.on_complete([&result](std::string body, unsigned status) {
        if (status == 200)
            result = std::move(body);
    }).perform_sync();
    return result;
}

static std::optional<PauseJob> current_pause_job(const PauseConnection &connection)
{
    constexpr size_t max_status_size = 256 * 1024;
    const auto moon_status = json::parse(
        pause_http_get(connection, "/printer/objects/query?print_stats&virtual_sdcard", max_status_size), nullptr, false);
    if (moon_status.contains("result")) {
        const auto &status = moon_status.at("result").at("status");
        const auto &stats = status.at("print_stats");
        const auto &card = status.at("virtual_sdcard");
        const auto state = stats.at("state").get<std::string>();
        if (state != "printing" && state != "paused")
            return {};
        const size_t size = card.at("file_size").get<size_t>();
        const size_t position = card.at("file_position").get<size_t>();
        const double elapsed = stats.value("print_duration", 0.);
        const double remaining = elapsed >= 60. && position > 0 && position < size ?
            elapsed * double(size - position) / double(position) : 0.;
        return PauseJob{stats.at("filename").get<std::string>(), size, position, 0, remaining, state == "paused", true};
    }
    if (connection.type == htMoonraker)
        return {};

    const auto octo = json::parse(pause_http_get(connection, "/api/job", max_status_size), nullptr, false);
    if (!octo.contains("state"))
        return {};
    const auto state = octo.at("state").get<std::string>();
    if (state != "Printing" && state != "Paused" && state != "Pausing")
        return {};
    const auto &file = octo.at("job").at("file");
    const auto &progress = octo.at("progress");
    if (file.at("origin") != "local" || !progress.at("filepos").is_number_unsigned())
        return {};
    const auto &path = file.contains("path") ? file.at("path") : file.at("name");
    const double remaining = progress.contains("printTimeLeft") && progress.at("printTimeLeft").is_number() ?
        progress.at("printTimeLeft").get<double>() : 0.;
    return PauseJob{path.get<std::string>(), file.at("size").get<size_t>(), progress.at("filepos").get<size_t>(),
                    file.value("date", int64_t{0}), remaining, state != "Printing", false};
}

// Encode each component so the request stays under the configured server's G-code directory.
static std::string encode_pause_file(std::string_view name)
{
    std::string path;
    while (!name.empty()) {
        const auto slash = name.find('/');
        const auto part = name.substr(0, slash);
        if (part.empty() || part == "." || part == ".." || part.find('\\') != std::string_view::npos)
            return {};
        path += "/" + Http::url_encode(std::string(part));
        if (slash == std::string_view::npos)
            return path;
        name.remove_prefix(slash + 1);
    }
    return {};
}

static std::vector<ScheduledPause> find_scheduled_pauses(std::string_view gcode)
{
    unsigned layer = 0;
    size_t offset = 0;
    std::vector<ScheduledPause> pauses;
    while (!gcode.empty()) {
        const size_t eol = gcode.find('\n');
        auto line = gcode.substr(0, eol);
        if (!line.empty() && line.back() == '\r')
            line.remove_suffix(1);
        if (line == "; CHANGE_LAYER" || line == ";LAYER_CHANGE")
            ++layer;
        else if (line == "; PAUSE_PRINTING" || line == ";PAUSE_PRINT")
            pauses.push_back({offset, layer});
        if (eol == std::string_view::npos)
            break;
        gcode.remove_prefix(eol + 1);
        offset += eol + 1;
    }
    return pauses;
}

static PauseReading poll_next_pause(const PauseConnection &connection,
    std::shared_ptr<const PauseSchedule> cached, size_t last_position)
{
    try {
        const auto job = current_pause_job(connection);
        if (!job || job->position >= job->size || job->size > pause_max_file_size)
            return {};
        if (!cached || cached->file != job->file || cached->size != job->size ||
            cached->moonraker != job->moonraker || cached->revision != job->revision ||
            job->position < last_position ||
            (cached->retry != PauseClock::time_point{} && PauseClock::now() >= cached->retry)) {
            const auto path = encode_pause_file(job->file);
            if (path.empty())
                return {};
            auto schedule = std::make_shared<PauseSchedule>();
            schedule->file = job->file;
            schedule->size = job->size;
            schedule->revision = job->revision;
            schedule->moonraker = job->moonraker;
            const auto gcode = pause_http_get(connection,
                (job->moonraker ? "/server/files/gcodes" : "/downloads/files/local") + path, pause_max_file_size);
            if (gcode.size() == job->size)
                schedule->pauses = find_scheduled_pauses(gcode);
            else
                schedule->retry = PauseClock::now() + std::chrono::minutes(1);
            cached = std::move(schedule);
        }

        PauseReading result;
        result.schedule = cached;
        result.position = job->position;
        const auto next = std::lower_bound(cached->pauses.begin(), cached->pauses.end(), job->position,
            [](const ScheduledPause &pause, size_t position) { return pause.offset < position; });
        if (next != cached->pauses.end()) {
            result.next = *next;
            const double seconds = job->remaining_seconds *
                double(next->offset - job->position) / double(job->size - job->position);
            if (!job->paused && seconds > 0. && seconds < 60. * 60. * 24. * 30.)
                result.minutes = int(std::ceil(seconds / 60.));
        }
        return result;
    } catch (const json::exception &) {
        return {};
    }
}

} // namespace

struct PrinterPauseMonitor {
    std::optional<PauseConnection> connection;
    std::optional<PauseConnection> request_connection;
    std::future<PauseReading> pending;
    PauseReading reading;
};

// The strings of the page shown when the printer has no connection set up
// (resources/web/orca/missing_connection.html), keyed by its data-i18n ids.
static void add_page_strings(wxWebView *webView)
{
    const nlohmann::json strings = {
        {"printer_connection", _u8L("Printer Connection")},
        {"printer_connection_setup", _u8L("Please set up your printer connection to view the device.")},
        {"connect_printers", _u8L("Connect printers")},
    };
    webView->AddUserScript(wxString::FromUTF8(WebViewHostDialog::localized_strings_script(strings)));
}

PrinterWebView::PrinterWebView(wxWindow *parent)
        : wxPanel(parent, wxID_ANY, wxDefaultPosition, wxDefaultSize)
    , m_browser(nullptr)
    , m_zoomFactor(100)
    , m_apikey()
    , m_apikey_sent(false)
    , m_url_deferred()
    , m_handler(std::make_unique<PrinterWebViewHandler>(*this))
    , m_pause_timer(this)
    , m_pause_monitor(std::make_unique<PrinterPauseMonitor>())
 {

    wxBoxSizer* topsizer = new wxBoxSizer(wxVERTICAL);

      // Create the webview
    create_browser();
    m_reset_on_show = WebView::NeedsRecreateOnShow();

    SetSizer(topsizer);

    m_pause_label = new wxStaticText(this, wxID_ANY, wxEmptyString);
    topsizer->Add(m_pause_label, 0, wxEXPAND | wxALL, FromDIP(8));
    m_pause_label->Hide();
    topsizer->Add(m_browser, wxSizerFlags().Expand().Proportion(1));
    Bind(wxEVT_TIMER, &PrinterWebView::update_next_pause, this, m_pause_timer.GetId());
    m_pause_timer.Start(3000);

    // Log backend information
    /* m_browser->GetUserAgent() may lead crash
    if (wxGetApp().get_mode() == comDevelop) {
        wxLogMessage(wxWebView::GetBackendVersionInfo().ToString());
        wxLogMessage("Backend: %s Version: %s", m_browser->GetClassInfo()->GetClassName(),
            wxWebView::GetBackendVersionInfo().ToString());
        wxLogMessage("User Agent: %s", m_browser->GetUserAgent());
    }
    */

    //Connect the idle events
    Bind(wxEVT_CLOSE_WINDOW, &PrinterWebView::OnClose, this);

 }

PrinterWebView::~PrinterWebView()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " Start";
    SetEvtHandlerEnabled(false);
    m_pause_timer.Stop();
    m_handler.reset();

    // Destroy the webview
    if(m_browser){
        m_browser->Destroy();
        m_browser = nullptr;
    }


    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << " End";
}

void PrinterWebView::create_browser()
{
    m_browser = WebView::CreateWebView(this, "");
    add_page_strings(m_browser);

#ifdef __linux__
    inject_vue_resize_workaround(m_browser);

    auto cookiesPath = boost::filesystem::path(data_dir() + "/cache/cookies.db");
    auto wv = static_cast<WebKitWebView*>(m_browser->GetNativeBackend());
    auto wv_ctx = webkit_web_view_get_context(wv);
    auto cookieManager = webkit_web_context_get_cookie_manager(wv_ctx);
    webkit_cookie_manager_set_persistent_storage(cookieManager, cookiesPath.c_str(), WEBKIT_COOKIE_PERSISTENT_STORAGE_SQLITE);
#endif

    m_browser->Bind(wxEVT_WEBVIEW_ERROR, &PrinterWebView::OnError, this);
    m_browser->Bind(wxEVT_WEBVIEW_LOADED, &PrinterWebView::OnLoaded, this);
    m_browser->Bind(wxEVT_WEBVIEW_NEWWINDOW, &PrinterWebView::OnNewWindow, this);
    m_browser->Bind(wxEVT_WEBVIEW_SCRIPT_MESSAGE_RECEIVED, &PrinterWebView::OnScriptMessage, this);
    update_mode();
}

void PrinterWebView::reset_browser()
{
    m_browser->Destroy(); // also removes it from the sizer
    create_browser();
    GetSizer()->Add(m_browser, wxSizerFlags().Expand().Proportion(1));
    Layout();

    // OnLoaded may have cleared m_url_deferred already, so requeue the last url for Show().
    m_apikey_sent  = false;
    m_url_loaded   = false;
    m_url_deferred = m_url;
}

// Same lookup as create_printer_webview_handler().
static PrintHostType active_host_type()
{
    if (wxGetApp().preset_bundle == nullptr)
        return htOctoPrint;
    return wxGetApp().preset_bundle->printers.get_edited_preset().config.option<ConfigOptionEnum<PrintHostType>>("host_type")->value;
}

void PrinterWebView::update_next_pause(wxTimerEvent &)
{
    auto &monitor = *m_pause_monitor;
    if (!IsShownOnScreen() || wxGetApp().preset_bundle == nullptr)
        return;

    const auto &config = wxGetApp().preset_bundle->printers.get_edited_preset().config;
    const auto host_type = active_host_type();
    std::optional<PauseConnection> connection;
    if ((host_type == htOctoPrint || host_type == htMoonraker) && !m_url.empty() && !m_url.StartsWith("file:")) {
        std::string url = config.opt_string("print_host");
        if (!url.empty()) {
            if (url.find("://") == std::string::npos)
                url.insert(0, "http://");
            const wxURI uri(wxString::FromUTF8(url));
            if ((uri.GetScheme() == "http" || uri.GetScheme() == "https") && uri.HasServer() &&
                !uri.HasUserInfo() && !uri.HasQuery() && !uri.HasFragment()) {
                while (url.back() == '/')
                    url.pop_back();
                connection = PauseConnection{std::move(url), config.opt_string("printhost_apikey"),
                                             config.opt_string("printhost_cafile"), host_type};
            }
        }
    }
    if (!(monitor.connection == connection)) {
        monitor.connection = connection;
        monitor.reading = {};
    }

    if (monitor.pending.valid() && monitor.pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        auto reading = monitor.pending.get();
        if (monitor.request_connection == connection)
            monitor.reading = std::move(reading);
    }
    if (connection && !monitor.pending.valid()) {
        monitor.request_connection = connection;
        monitor.pending = std::async(std::launch::async, poll_next_pause,
            *connection, monitor.reading.schedule, monitor.reading.position);
    }

    wxString message;
    if (monitor.reading.next) {
        const auto layer = monitor.reading.next->layer;
        if (layer != 0 && monitor.reading.minutes) {
            const int minutes = *monitor.reading.minutes;
            // TRN: %u is the layer number and %d is the estimated number of minutes.
            message = wxString::Format(_L_PLURAL("Next scheduled pause at layer %u (about %d minute)",
                                                 "Next scheduled pause at layer %u (about %d minutes)", minutes),
                                       layer, minutes);
        } else if (layer != 0)
            message = wxString::Format(_L("Next scheduled pause at layer %u"), layer);
        else
            message = _L("A scheduled pause is coming up");
    }

    if (m_pause_label->GetLabel() != message) {
        m_pause_label->SetLabel(message);
        m_pause_label->Show(!message.empty());
        Layout();
    }
}

void PrinterWebView::load_url(wxString& url, wxString apikey)
{
//    this->Show();
//    this->Raise();
    const PrintHostType host_type = active_host_type();
    // Selecting the tab requests the same page again; navigating would reload it and drop its state.
    if (m_url_loaded && url == m_url && apikey == m_apikey && host_type == m_host_type)
        return;

    m_pause_monitor->connection.reset();
    m_pause_monitor->request_connection.reset();
    m_pause_monitor->reading = {};
    if (m_pause_label->Hide()) {
        m_pause_label->SetLabel(wxEmptyString);
        Layout();
    }
    m_url = url;
    m_apikey = apikey;
    m_host_type = host_type;
    m_apikey_sent = false;
    m_url_loaded = false;
    m_handler = create_printer_webview_handler(*this);

    // Orca: IsShownOnScreen(), not IsShown(): the idle prebuild builds this view inside the hidden
    // Device tab, and a new panel counts as shown, so the page and its camera stream would start
    // before the tab is opened. Show() loads the deferred page.
    if (this->IsShownOnScreen()) {
        //ORCA: m_url_deferred will be cleared on load success
        //m_url_deferred.clear();
        m_browser->LoadURL(url);
    } else {
        m_url_deferred = url;
    }
    //m_browser->SetFocus();
    UpdateState();
}

bool PrinterWebView::Show(bool show)
{
    if (show && std::exchange(m_reset_on_show, false))
        reset_browser();
    if (show && !m_url_deferred.empty()) {
        m_browser->LoadURL(m_url_deferred);
        //ORCA: m_url_deferred will be cleared on load success
        //m_url_deferred.clear();
    }
    return wxPanel::Show(show);
}

void PrinterWebView::reload()
{
    m_browser->Reload();
}

void PrinterWebView::update_mode()
{
    m_browser->EnableAccessToDevTools(wxGetApp().app_config->get_bool("developer_mode"));
}

/**
 * Method that retrieves the current state from the web control and updates the
 * GUI the reflect this current state.
 */
void PrinterWebView::UpdateState() {
  // SetTitle(m_browser->GetCurrentTitle());

}

void PrinterWebView::OnClose(wxCloseEvent& evt)
{
    this->Hide();
}

void PrinterWebView::SendAPIKey()
{
    if (m_apikey_sent || m_apikey.IsEmpty())
        return;
    m_apikey_sent   = true;
    wxString script = wxString::Format(R"(
    // Check if window.fetch exists before overriding
    if (window.fetch) {
        const originalFetch = window.fetch;
        window.fetch = function(input, init = {}) {
            init.headers = init.headers || {};
            init.headers['X-API-Key'] = '%s';
            return originalFetch(input, init);
        };
    }
)",
                                       m_apikey);
    m_browser->RemoveAllUserScripts();
    
    // RemoveAllUserScripts causes WebView to forget about our script message handler, 
    // so re-add it here.
    m_browser->RemoveScriptMessageHandler("wx");
    // Mark before adding: on WKWebView the add yields in RunScript() after registering "wx",
    // and CreateWebView()'s deferred add, if it runs in that yield, would register it again.
    WebView::MarkScriptMessageHandlerAdded(m_browser);
    if (!m_browser->AddScriptMessageHandler("wx"))
        wxLogError("Could not add script message handler");

#ifdef __linux__
    // Re-inject the vue-resize/WebKitGTK workaround that RemoveAllUserScripts just cleared.
    inject_vue_resize_workaround(m_browser);
#endif
    add_page_strings(m_browser);

    m_browser->AddUserScript(script);
    m_browser->Reload();
}

void PrinterWebView::OnError(wxWebViewEvent &evt)
{
    auto e = "unknown error";
    switch (evt.GetInt()) {
      case wxWEBVIEW_NAV_ERR_CONNECTION:
        e = "wxWEBVIEW_NAV_ERR_CONNECTION";
        break;
      case wxWEBVIEW_NAV_ERR_CERTIFICATE:
        e = "wxWEBVIEW_NAV_ERR_CERTIFICATE";
        break;
      case wxWEBVIEW_NAV_ERR_AUTH:
        e = "wxWEBVIEW_NAV_ERR_AUTH";
        break;
      case wxWEBVIEW_NAV_ERR_SECURITY:
        e = "wxWEBVIEW_NAV_ERR_SECURITY";
        break;
      case wxWEBVIEW_NAV_ERR_NOT_FOUND:
        e = "wxWEBVIEW_NAV_ERR_NOT_FOUND";
        break;
      case wxWEBVIEW_NAV_ERR_REQUEST:
        e = "wxWEBVIEW_NAV_ERR_REQUEST";
        break;
      case wxWEBVIEW_NAV_ERR_USER_CANCELLED:
        e = "wxWEBVIEW_NAV_ERR_USER_CANCELLED";
        break;
      case wxWEBVIEW_NAV_ERR_OTHER:
        e = "wxWEBVIEW_NAV_ERR_OTHER";
        break;
      }
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__<< boost::format(": error loading page %1% %2% %3% %4%") %evt.GetURL() %evt.GetTarget() %e %evt.GetString();
}

void PrinterWebView::OnLoaded(wxWebViewEvent& evt)
{
    // The web view's initial empty document (about:blank on WebKit) is not the requested page.
    if (evt.GetURL().IsEmpty() || evt.GetURL() == "about:blank")
        return;
    //ORCA: url loaded successfully, safe to clear
    m_url_deferred.clear();
    m_url_loaded = true;
    SendAPIKey();
  
    if (m_handler != nullptr) {
        m_handler->on_loaded(evt);
        return;
    }
}

void PrinterWebView::OnNewWindow(wxWebViewEvent& evt)
{
  const wxString url = evt.GetURL();
  if (!url.empty())
    wxLaunchDefaultBrowser(url);
  evt.Veto();
}

void PrinterWebView::OnScriptMessage(wxWebViewEvent& evt)
{
    if (evt.GetString() == "unoConnectPrinter") {
        const wxString setup_url = file_url_from_path(boost::filesystem::path(resources_dir()) / "web/orca/missing_connection.html");
        if (m_browser->GetCurrentURL() == setup_url && (evt.GetURL().empty() || evt.GetURL() == setup_url)) {
            CallAfter([this] {
                if (!IsShownOnScreen())
                    return;
                PhysicalPrinterDialog dialog(this);
                dialog.ShowModal();
            });
        }
        return;
    }
  if (m_handler != nullptr)
    m_handler->on_script_message(evt);
}


} // GUI
} // Slic3r
