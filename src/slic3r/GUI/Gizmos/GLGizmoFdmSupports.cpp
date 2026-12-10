#include "GLGizmoFdmSupports.hpp"

#include "libslic3r/Model.hpp"
#include "libslic3r/SmartOverhang.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Utils.hpp"
//BBS
#include "libslic3r/Layer.hpp"
#include "libslic3r/Thread.hpp"

//#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLCanvas3D.hpp"
#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/Shortcuts.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include "slic3r/GUI/Plater.hpp"
#include "slic3r/GUI/Jobs/Job.hpp"
#include "slic3r/GUI/Jobs/Worker.hpp"
#include "slic3r/GUI/GUI_ObjectList.hpp"
#include "slic3r/GUI/format.hpp"
#include "slic3r/GUI/GUI.hpp"
#include "slic3r/Utils/UndoRedo.hpp"
#include "GLGizmoUtils.hpp"

#include <boost/chrono/duration.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/system/error_code.hpp>
#include <exception>
#include <stdexcept>
#include <cstddef>
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <glad/gl.h>

#include <boost/log/trivial.hpp>
#include <string>
#include "slic3r/GUI/Gizmos/GLGizmoPainterBase.hpp"
#include <utility>
#include "slic3r/GUI/Gizmos/GLGizmoBase.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#include <imgui.h>
#include <vector>
#include "libslic3r/PrintConfig.hpp"
#include <math.h>
#include "libslic3r/Point.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/TriangleSelector.hpp"
#include "slic3r/GUI/Event.hpp"
#include <wx/busycursor.h>
#include <wx/button.h>
#include <wx/choice.h>
#include <wx/colour.h>
#include <wx/dcbuffer.h>
#include <wx/defs.h>
#include <wx/dialog.h>
#include <wx/gdicmn.h>
#include <wx/msgdlg.h>
#include <wx/numformatter.h>
#include <wx/object.h>
#include <wx/panel.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/string.h>
#include <wx/textctrl.h>
#include <wx/weakref.h>
#include <memory>
#include <mutex>
#include "slic3r/GUI/GLModel.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "slic3r/GUI/3DScene.hpp"
#include <wx/event.h>
#include "libslic3r/Color.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/CutUtils.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ObjectID.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintBase.hpp"
#include "slic3r/GUI/Gizmos/GLGizmosCommon.hpp"
#include "slic3r/GUI/Gizmos/GLGizmosManager.hpp"
#include "slic3r/GUI/I18N.hpp"
#include "slic3r/GUI/Selection.hpp"
#include "slic3r/GUI/GUI_Utils.hpp"

namespace Slic3r::GUI {

class CompareOverhangSlices final : public Job
{
public:
    CompareOverhangSlices(const ModelObject &object, TriangleMesh corrected, DynamicPrintConfig config,
                         bool clear_enforcers, wxWindow *parent)
        : m_config(std::move(config)), m_corrected(std::move(corrected)), m_clear_enforcers(clear_enforcers),
          m_parent(parent)
    {
        m_model.add_object(object);
    }

    void process(Ctl &ctl) override
    {
        m_original = estimate(ctl, 0, _u8L("Slicing the original model"));
        if (ctl.was_canceled())
            return;
        ModelVolume *volume = m_model.objects.front()->volumes.front();
        const auto painting = volume->save_painting();
        volume->set_mesh(std::move(m_corrected));
        volume->restore_painting(painting);
        if (m_clear_enforcers) {
            EnforcerBlockerStateMap states;
            for (size_t i = 0; i < states.size(); ++i)
                states[i] = static_cast<EnforcerBlockerType>(i);
            states[size_t(EnforcerBlockerType::ENFORCER)] = EnforcerBlockerType::NONE;
            volume->supported_facets.remap_states(*volume, states);
        }
        volume->calculate_convex_hull();
        volume->invalidate_convex_hull_2d();
        volume->set_new_unique_id();
        m_model.objects.front()->invalidate_bounding_box();
        m_modified = estimate(ctl, 50, _u8L("Slicing the model with chamfer"));
        ctl.update_status(100);
    }

    void finalize(bool canceled, std::exception_ptr &error) override
    {
        wxWindow *parent = m_parent.get();
        if (parent == nullptr)
            parent = wxGetApp().GetTopWindow();
        if (canceled) {
            error = nullptr;
            return;
        }
        if (error) {
            wxString details;
            try {
                std::rethrow_exception(error);
            } catch (const std::exception &e) {
                details = from_u8(e.what());
            } catch (...) {}
            error = nullptr;
            wxMessageBox(format_wxstr(_L("Could not compare the two slices.\n%1%"), details),
                         _L("Compare slices"), wxOK | wxICON_INFORMATION, parent);
            return;
        }
        const auto amount = [](double value) { return wxNumberFormatter::ToString(value, 2); };
        const wxString summary = format_wxstr(_L(
            "Estimated print time: %1% → %2%\nFilament (m): %3% → %4%\nSupport volume (mm³): %5% → %6%\nSupport removed (mm³): %7%"),
            from_u8(m_original.time), from_u8(m_modified.time), amount(m_original.filament_mm / 1000.),
            amount(m_modified.filament_mm / 1000.), amount(m_original.support_mm3), amount(m_modified.support_mm3),
            amount(m_original.support_mm3 - m_modified.support_mm3));
        wxMessageBox(summary, _L("Compare slices"), wxOK | wxICON_INFORMATION, parent);
    }

private:
    struct Estimate {
        std::string time;
        double filament_mm = 0.;
        double support_mm3 = 0.;
    };

    Estimate estimate(Ctl &ctl, int offset, const std::string &status)
    {
        namespace fs = boost::filesystem;
        const auto path = fs::temp_directory_path() / fs::unique_path("uno-overhang-%%%%-%%%%-%%%%.gcode");
        ScopeGuard cleanup([&path] {
            boost::system::error_code err;
            fs::remove(path, err);
            fs::remove(path.string() + ".tmp", err);
        });
        Print print;
        print.set_status_callback([&](const PrintBase::SlicingStatus &progress) {
            if (ctl.was_canceled())
                print.cancel();
            else if (progress.percent >= 0)
                ctl.update_status(offset + std::min(progress.percent, 100) / 2, status);
        });
        print.apply(m_model, m_config);
        const auto error = print.validate();
        if (!error.string.empty())
            throw std::runtime_error(error.string);
        print.process();
        if (ctl.was_canceled())
            return {};
        GCodeProcessorResult result;
        print.export_gcode(path.string(), &result);
        const auto &statistics = print.print_statistics();
        double support = 0.;
        for (const auto &[tool, volume] : result.print_statistics.support_volumes_per_extruder)
            support += volume;
        return {statistics.estimated_normal_print_time, statistics.total_used_filament, support};
    }

    Model m_model;
    DynamicPrintConfig m_config;
    TriangleMesh m_corrected;
    bool m_clear_enforcers;
    wxWeakRef<wxWindow> m_parent;
    Estimate m_original;
    Estimate m_modified;
};

static bool confirm_overhang_chamfer(wxWindow *parent, const ModelObject &object, const Transform3d &transform, bool clear_enforcers,
    const indexed_triangle_set &original, const indexed_triangle_set &highlighted, const SmartOverhang::Chamfer &candidate)
{
    wxDialog dialog(parent, wxID_ANY, _L("Smart Overhang"));
    auto *layout = new wxBoxSizer(wxVERTICAL);
    auto *views = new wxBoxSizer(wxHORIZONTAL);
    const BoundingBoxf3 bounds = bounding_box(original);
    const Vec3f slope = candidate.changed_shape.vertices[1] - candidate.changed_shape.vertices[0];
    const int axis = std::abs(slope.x()) > std::abs(slope.y()) ? 0 : 1;
    const auto add_view = [&](const wxString &caption, const indexed_triangle_set &mesh,
                              const indexed_triangle_set &overlay, bool modified) {
        auto *view_layout = new wxBoxSizer(wxVERTICAL);
        view_layout->Add(new wxStaticText(&dialog, wxID_ANY, caption), 0, wxBOTTOM, 6);
        auto *panel = new wxPanel(&dialog);
        panel->SetMinSize(dialog.FromDIP(wxSize(220, 170)));
        panel->SetBackgroundStyle(wxBG_STYLE_PAINT);
        view_layout->Add(panel, 1, wxEXPAND);
        views->Add(view_layout, 1, wxEXPAND | (modified ? wxLEFT : 0), 12);

        panel->Bind(wxEVT_PAINT, [panel, bounds, axis, &mesh, &overlay, modified, removed = candidate.removes_material](wxPaintEvent &) {
            wxAutoBufferedPaintDC dc(panel);
            dc.SetBackground(wxBrush(panel->GetBackgroundColour()));
            dc.Clear();
            const wxSize size = panel->GetClientSize();
            const double margin = panel->FromDIP(12);
            const double scale = std::min((size.x - 2. * margin) / bounds.size()[axis],
                                          (size.y - 2. * margin) / bounds.size().z());
            if (scale <= 0.)
                return;
            const Vec3d center = bounds.center();
            const auto project = [&](const Vec3f &vertex) {
                return wxPoint(int(std::lround(size.x / 2. + (vertex[axis] - center[axis]) * scale)),
                               int(std::lround(size.y / 2. - (vertex.z() - center.z()) * scale)));
            };
            const auto draw = [&](const indexed_triangle_set &faces, wxColour color, bool edge) {
                dc.SetPen(edge ? wxPen(color, panel->FromDIP(2)) : *wxTRANSPARENT_PEN);
                dc.SetBrush(wxBrush(color));
                for (const auto &face : faces.indices) {
                    const wxPoint points[] = {project(faces.vertices[face[0]]), project(faces.vertices[face[1]]),
                                              project(faces.vertices[face[2]])};
                    if (edge)
                        dc.DrawLines(3, points);
                    else
                        dc.DrawPolygon(3, points);
                }
            };
            draw(mesh, wxColour(112, 119, 128), false);
            const wxColour changed = removed ? wxColour(226, 118, 32) : wxColour(24, 149, 83);
            draw(overlay, modified ? changed : wxColour(207, 48, 48), !modified);
        });
    };
    add_view(_L("Original model"), original, highlighted, false);
    add_view(_L("Model with chamfer"), candidate.mesh, candidate.changed_shape, true);
    layout->Add(views, 1, wxEXPAND | wxALL, 12);
    layout->Add(new wxStaticText(&dialog, wxID_ANY,
        format_wxstr(candidate.removes_material ? _L("The chamfer removes %1% mm³. Apply it to the selected part?") :
                                                _L("The chamfer adds %1% mm³. Apply it to the selected part?"),
                     wxNumberFormatter::ToString(candidate.volume, 2))), 0, wxLEFT | wxRIGHT | wxBOTTOM, 12);
    auto *compare = new wxButton(&dialog, wxID_ANY, _L("Compare slices"));
    compare->Bind(wxEVT_BUTTON, [&](wxCommandEvent &) {
        auto *plater = wxGetApp().plater();
        auto &worker = plater->get_ui_job_worker();
        if (!worker.is_idle() || plater->is_background_process_slicing()) {
            wxMessageBox(_L("Wait for the current slice to finish."), _L("Compare slices"),
                         wxOK | wxICON_INFORMATION, &dialog);
            return;
        }
        TriangleMesh corrected(candidate.mesh);
        corrected.transform(transform.inverse(), true);
        auto job = std::make_shared<CompareOverhangSlices>(object, std::move(corrected),
                                                           wxGetApp().preset_bundle->full_config(), clear_enforcers, &dialog);
        if (worker.push(std::move(job)))
            compare->Disable();
    });
    layout->Add(compare, 0, wxLEFT | wxRIGHT, 12);
    auto *buttons = dialog.CreateSeparatedButtonSizer(wxOK | wxCANCEL);
    layout->Add(buttons, 0, wxEXPAND | wxALL, 12);
    if (auto *cancel = wxDynamicCast(dialog.FindWindow(wxID_CANCEL), wxButton))
        cancel->SetDefault();
    dialog.SetSizerAndFit(layout);
    dialog.CentreOnParent();
    return dialog.ShowModal() == wxID_OK;
}

GLGizmoFdmSupports::GLGizmoFdmSupports(GLCanvas3D& parent, const std::string& icon_filename, unsigned int sprite_id)
    : GLGizmoPainterBase(parent, icon_filename, sprite_id), m_current_tool(ImGui::CircleButtonIcon)
{
    m_tool_type = ToolType::BRUSH;
    m_cursor_type = TriangleSelector::CursorType::CIRCLE;
}

void GLGizmoFdmSupports::on_shutdown()
{
    //BBS
    //wait the thread
    if (m_thread.joinable()) {
        Print *print = m_print_instance.print_object->print();
        if (print) {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "cancel the print";
            print->cancel();
        }
        //join the thread
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "try to join thread for 2000 ms";
        auto ret = m_thread.try_join_for(boost::chrono::milliseconds(2000));
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "join thread returns "<<ret;
    }

    m_print_instance.print_object = NULL;
    m_print_instance.model_instance = NULL;

    m_highlight_by_angle_threshold_deg = 0.f;
    m_parent.use_slope(false);
    m_parent.toggle_model_objects_visibility(true);
}

//BBS: add on_open
void GLGizmoFdmSupports::on_opening()
{
    m_angle_threshold_deg = 40;
    m_parent.set_slope_normal_angle(90.f - m_angle_threshold_deg);
    if (! m_parent.is_using_slope()) {
        m_parent.use_slope(true);
        m_parent.set_as_dirty();
    }
    m_print_instance.print_object = NULL;
    m_print_instance.model_instance = NULL;
    m_edit_state = state_idle;

    m_volume_ready = false;
    m_volume_valid = false;
}

std::string GLGizmoFdmSupports::on_get_name() const
{
    return _u8L("Support Painting");
}

bool GLGizmoFdmSupports::on_init()
{
    // BBS
    m_shortcut = Shortcut::GizmoFdmSupports;

    m_desc["perform"]            = _L("Apply");
    m_desc["on_overhangs_only"]  = _L("On highlighted overhangs only");
    m_desc["remove_all"]         = _L("Erase all");
    m_desc["highlight_by_angle"] = _L("Highlight overhangs");
    m_desc["tool_type"]          = _L("Tool type");
    m_desc["gap_fill"]           = _L("Gap fill");
    m_desc["cursor_size"]        = _L("Brush size");
    m_desc["smart_fill_angle"]   = _L("Smart fill angle");
    m_desc["gap_area"]           = _L("Gap area");


    const wxString ctrl  = GUI::shortkey_ctrl_prefix();
    const wxString shift = GUI::shortkey_shift_prefix();

    std::pair<wxString, wxString> enforce_shortcut  = {_L("Left mouse button"),         _L("Enforce supports")};
    std::pair<wxString, wxString> block_shortcut    = {_L("Right mouse button"),        _L("Block supports")};
    std::pair<wxString, wxString> remove_shortcut   = {shift + _L("Left mouse button"), _L("Erase")};

    m_shortcuts_brush = {
        enforce_shortcut, 
        block_shortcut, 
        remove_shortcut,
        {ctrl + _L("Mouse wheel"), m_desc["cursor_size"]}
    };

    m_shortcuts_bucket_fill = {
        enforce_shortcut, 
        block_shortcut, 
        remove_shortcut,
        {ctrl + _L("Mouse wheel"),  m_desc["smart_fill_angle"]}
    };

    m_shortcuts_gap_fill = {
        {ctrl + _L("Mouse wheel"), _L("Gap area")}
    };

    m_print_instance = PrintInstance();
    return true;
}

void GLGizmoFdmSupports::render_painter_gizmo()
{
    const Selection& selection = m_parent.get_selection();

    glsafe(::glEnable(GL_BLEND));
    glsafe(::glEnable(GL_DEPTH_TEST));

    render_triangles(selection);
    //BBS: draw support volumes
    if (m_volume_ready && m_support_volume && (m_edit_state != state_generating))
    {
        // TODO: FIXME
        m_support_volume->set_render_color({0.f, 0.7f, 0.f, 0.7f});
        m_support_volume->render();
    }

    m_c->object_clipper()->render_cut();
    m_c->instances_hider()->render_cut();
    render_cursor();

    glsafe(::glDisable(GL_BLEND));
}

bool GLGizmoFdmSupports::on_tool_shortcut(Shortcut shortcut)
{
    switch (shortcut) {
    case Shortcut::PaintToolFill:    m_current_tool = ImGui::FillButtonIcon; break;
    case Shortcut::PaintToolSphere:  m_current_tool = ImGui::SphereButtonIcon; break;
    case Shortcut::PaintToolCircle:  m_current_tool = ImGui::CircleButtonIcon; break;
    case Shortcut::PaintToolGapFill: m_current_tool = ImGui::GapFillIcon; break;
    default: return false;
    }
    return true;
}

void GLGizmoFdmSupports::on_set_state()
{
    GLGizmoPainterBase::on_set_state();

    if (get_state() == On) {
        m_support_threshold_angle = -1;
    }
    else if (get_state() == Off) {
        ModelObject* mo = m_c->selection_info()->model_object();
        if (mo) Slic3r::save_object_mesh(*mo);
    }
}

void GLGizmoFdmSupports::on_render_input_window(float x, float y, float bottom_limit)
{
    init_print_instance();
    if (! m_c->selection_info()->model_object())
        return;

    float  scale       = m_parent.get_scale();
    #ifdef WIN32
        int dpi = get_dpi_for_window(wxGetApp().GetTopWindow());
        scale *= (float) dpi / (float) DPI_DEFAULT;
    #endif // WIN32

    // BBS
    wchar_t old_tool = m_current_tool;

    int support_threshold_angle = get_selection_support_threshold_angle();
    // when support painting tool is on, reset highlight threshold angle
    if (m_support_threshold_angle == -1) {
        m_highlight_by_angle_threshold_deg = support_threshold_angle;
        m_parent.set_slope_normal_angle(90.f - m_highlight_by_angle_threshold_deg);
    }
    m_support_threshold_angle = support_threshold_angle;

    const float approx_height = m_imgui->scaled(23.f);
    y = std::min(y, bottom_limit - approx_height);

    GizmoImguiSetNextWIndowPos(x, y, ImGuiCond_Always, 0.0f, 0.0f);

    //BBS
    ImGuiWrapper::push_toolbar_style(m_parent.get_scale());
    float f_scale = m_parent.get_gizmos_manager().get_layout_scale();
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6.0f, 4.0f * f_scale));

    GizmoImguiBegin(get_name(), ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);

    // First calculate width of all the texts that are could possibly be shown. We will decide set the dialog width based on that:
    const float space_size = m_imgui->get_style_scaling() * 8;
    const float cursor_slider_left      = m_imgui->calc_text_size(m_desc.at("cursor_size")).x + m_imgui->scaled(1.5f);
    const float gap_fill_slider_left    = m_imgui->calc_text_size(m_desc.at("gap_fill")).x + m_imgui->scaled(1.5f);
    const float highlight_slider_left   = m_imgui->calc_text_size(m_desc.at("highlight_by_angle")).x + m_imgui->scaled(1.5f);
    const float on_overhangs_only_width  = m_imgui->calc_text_size(m_desc["on_overhangs_only"]).x + m_imgui->scaled(1.5f);
    const float filter_btn_width        = m_imgui->calc_text_size(m_desc.at("perform")).x + m_imgui->scaled(1.5f);
    const float gap_area_txt_width = m_imgui->calc_text_size(m_desc.at("gap_area")).x + m_imgui->scaled(1.5f);
    const float smart_fill_angle_txt_width = m_imgui->calc_text_size(m_desc.at("smart_fill_angle")).x + m_imgui->scaled(1.5f);
    const float buttons_width           = filter_btn_width + m_imgui->scaled(1.5f);
    const float empty_button_width      = m_imgui->calc_button_size("").x;

    const float tips_width           = m_imgui->calc_text_size(_L("Auto support threshold angle: ") + " 90 ").x + m_imgui->scaled(1.5f);
    const float minimal_slider_width = m_imgui->scaled(4.f);

    float caption_max    = 0.f;
    float total_text_max = 0.f;
    for (const auto &t : std::array<std::string, 4>{"enforce", "block", "remove", "cursor_size"}) {
        caption_max    = std::max(caption_max, m_imgui->calc_text_size(m_desc[t + "_caption"]).x);
        total_text_max = std::max(total_text_max, m_imgui->calc_text_size(m_desc[t]).x);
    }
    total_text_max += caption_max + m_imgui->scaled(1.f);
    caption_max += m_imgui->scaled(1.f);

    const float sliders_left_width = std::max(gap_area_txt_width, std::max(smart_fill_angle_txt_width, std::max(cursor_slider_left, std::max(highlight_slider_left, gap_fill_slider_left))));
    const float slider_icon_width  = m_imgui->get_slider_icon_size().x;
    const float max_tooltip_width = ImGui::GetFontSize() * 20.0f;

    const float sliders_width = m_imgui->scaled(7.0f);
    const float drag_left_width = ImGui::GetStyle().WindowPadding.x + sliders_width - space_size;

    float drag_pos_times     = 0.7;

    ImGui::AlignTextToFramePadding();
    m_imgui->text(m_desc.at("tool_type"));
    std::array<wchar_t, 4> tool_ids = { ImGui::CircleButtonIcon, ImGui::SphereButtonIcon, ImGui::FillButtonIcon, ImGui::GapFillIcon };
    std::array<wchar_t, 4> icons;
    if (m_is_dark_mode)
        icons = { ImGui::CircleButtonDarkIcon, ImGui::SphereButtonDarkIcon, ImGui::FillButtonDarkIcon, ImGui::GapFillDarkIcon };
    else
        icons = { ImGui::CircleButtonIcon, ImGui::SphereButtonIcon, ImGui::FillButtonIcon, ImGui::GapFillIcon };

    std::array<wxString, 4> tool_tips = { _L("Circle"), _L("Sphere"), _L("Fill"), _L("Gap Fill") };
    for (int i = 0; i < tool_ids.size(); i++) {
        //std::string  str_label = std::string("##");
        //std::wstring btn_name = icons[i] + boost::nowide::widen(str_label);

        if (i != 0) ImGui::SameLine((empty_button_width + m_imgui->scaled(1.75f)) * i + m_imgui->scaled(1.3f));

        bool is_active = m_current_tool == tool_ids[i];
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.f);
        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding  , 3.f * scale);
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding   , ImVec2(4.f * scale, 4.f * scale));
        ImGui::PushStyleColor(ImGuiCol_Text         , ImVec4(1,1,1,1)); // ORCA Fixes icon rendered without colors while using Light theme
        ImGui::PushStyleColor(ImGuiCol_Button       , is_active ? ImVec4(0.f, .59f, .53f, .25f) : ImVec4(0,0,0,0));         // ORCA
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, is_active ? ImVec4(0.f, .59f, .53f, .25f) : ImVec4(.6f,.6f,.6f,.2f)); // ORCA
        ImGui::PushStyleColor(ImGuiCol_ButtonActive , is_active ? ImVec4(0.f, .59f, .53f, .30f) : ImVec4(0,0,0,0));         // ORCA
        ImGui::PushStyleColor(ImGuiCol_Border       , is_active ? ImGuiWrapper::COL_ORCA        : ImVec4(0,0,0,0));         // ORCA
        ImGui::PushStyleColor(ImGuiCol_BorderActive , is_active ? ImGuiWrapper::COL_ORCA        : ImVec4(0,0,0,0));         // ORCA matched color for fixing flicker on click
        bool btn_clicked = m_imgui->glyph_button(icons[i], ImVec2(16.f  * scale, 16.f  * scale)); // ORCA glyph_button for fixing unequal paddings
        ImGui::PopStyleColor(6);
        ImGui::PopStyleVar(3);

        if (btn_clicked && m_current_tool != tool_ids[i]) {
            m_current_tool = tool_ids[i];
            for (auto& triangle_selector : m_triangle_selectors) {
                triangle_selector->seed_fill_unselect_all_triangles();
                triangle_selector->request_update_render_data();
            }
        }

        if (ImGui::IsItemHovered()) {
            m_imgui->tooltip(tool_tips[i], max_tooltip_width);
        }
    }

    if (m_current_tool != old_tool)
        this->tool_changed(old_tool, m_current_tool);

    ImGui::Dummy(ImVec2(0.0f, ImGui::GetFontSize() * 0.1));

    if (m_current_tool == ImGui::CircleButtonIcon) {
        m_cursor_type = TriangleSelector::CursorType::CIRCLE;
        m_tool_type = ToolType::BRUSH;

        ImGui::AlignTextToFramePadding();
        m_imgui->text(m_desc.at("cursor_size"));
        ImGui::SameLine(sliders_left_width);
        ImGui::PushItemWidth(sliders_width);
        m_imgui->bbl_slider_float_style("##cursor_radius", &m_cursor_radius, CursorRadiusMin, CursorRadiusMax, "%.2f", 1.0f, true);
        ImGui::SameLine(drag_left_width + sliders_left_width);
        ImGui::PushItemWidth(1.5 * slider_icon_width);
        ImGui::BBLDragFloat("##cursor_radius_input", &m_cursor_radius, 0.05f, 0.0f, 0.0f, "%.2f");

        if (m_imgui->bbl_checkbox(_L("Vertical"), m_vertical_only)) {
            if (m_vertical_only) {
                m_horizontal_only = false;
            }
        }
        if (m_imgui->bbl_checkbox(_L("Horizontal"), m_horizontal_only)) {
            if (m_horizontal_only) {
                m_vertical_only = false;
            }
        }
    } else if (m_current_tool == ImGui::SphereButtonIcon) {
        m_cursor_type = TriangleSelector::CursorType::SPHERE;
        m_tool_type = ToolType::BRUSH;

        ImGui::AlignTextToFramePadding();
        m_imgui->text(m_desc.at("cursor_size"));
        ImGui::SameLine(sliders_left_width);
        ImGui::PushItemWidth(sliders_width);
        m_imgui->bbl_slider_float_style("##cursor_radius", &m_cursor_radius, CursorRadiusMin, CursorRadiusMax, "%.2f", 1.0f, true);
        ImGui::SameLine(drag_left_width + sliders_left_width);
        ImGui::PushItemWidth(1.5 * slider_icon_width);
        ImGui::BBLDragFloat("##cursor_radius_input", &m_cursor_radius, 0.05f, 0.0f, 0.0f, "%.2f");

        if (m_imgui->bbl_checkbox(_L("Vertical"), m_vertical_only)) {
            if (m_vertical_only) {
                m_horizontal_only = false;
            }
        }
        if (m_imgui->bbl_checkbox(_L("Horizontal"), m_horizontal_only)) {
            if (m_horizontal_only) {
                m_vertical_only = false;
            }
        }
    } else if (m_current_tool == ImGui::FillButtonIcon) {
        m_cursor_type = TriangleSelector::CursorType::POINTER;
        m_tool_type = ToolType::SMART_FILL;

        ImGui::AlignTextToFramePadding();
        m_imgui->text(m_desc["smart_fill_angle"]);
        std::string format_str = std::string("%.f") + I18N::translate_utf8("°",
                                                                            "Face angle threshold,"
                                                                            "placed after the number with no whitespace in between.");
        ImGui::SameLine(sliders_left_width);
        ImGui::PushItemWidth(sliders_width);
        if (m_imgui->bbl_slider_float_style("##smart_fill_angle", &m_smart_fill_angle, SmartFillAngleMin, SmartFillAngleMax,
                                            format_str.data(), 1.0f, true))
            for (auto& triangle_selector : m_triangle_selectors) {
                triangle_selector->seed_fill_unselect_all_triangles();
                triangle_selector->request_update_render_data();
            }
        ImGui::SameLine(drag_left_width + sliders_left_width);
        ImGui::PushItemWidth(1.5 * slider_icon_width);
        ImGui::BBLDragFloat("##smart_fill_angle_input", &m_smart_fill_angle, 0.05f, 0.0f, 0.0f, "%.2f");
    } else if (m_current_tool == ImGui::GapFillIcon) {
        m_tool_type = ToolType::GAP_FILL;
        m_cursor_type = TriangleSelector::CursorType::POINTER;

        ImGui::AlignTextToFramePadding();
        m_imgui->text(m_desc["gap_area"]);
        ImGui::SameLine(sliders_left_width);
        ImGui::PushItemWidth(sliders_width);
        std::string format_str = std::string("%.2f") + I18N::translate_utf8("", "Triangle patch area threshold,""triangle patch will be merged to neighbor if its area is less than threshold");
        m_imgui->bbl_slider_float_style("##gap_area", &TriangleSelectorPatch::gap_area, TriangleSelectorPatch::GapAreaMin, TriangleSelectorPatch::GapAreaMax, format_str.data(), 1.0f, true);
        ImGui::SameLine(drag_left_width + sliders_left_width);
        ImGui::PushItemWidth(1.5 * slider_icon_width);
        ImGui::BBLDragFloat("##gap_area_input", &TriangleSelectorPatch::gap_area, 0.05f, 0.0f, 0.0f, "%.2f");

        // Apply gap fill button
        if (m_imgui->button(m_desc.at("perform"))) {
            Plater::TakeSnapshot snapshot(wxGetApp().plater(), "Reset selection", UndoRedo::SnapshotType::GizmoAction);

            for (int i = 0; i < m_triangle_selectors.size(); i++) {
                TriangleSelectorPatch* ts_mm = dynamic_cast<TriangleSelectorPatch*>(m_triangle_selectors[i].get());
                ts_mm->update_selector_triangles();
                ts_mm->request_update_render_data(true);
            }
            update_model_object();
            m_parent.set_as_dirty();
        }
    }

    if (m_current_tool != ImGui::GapFillIcon) {
        m_imgui->bbl_checkbox(m_desc["on_overhangs_only"], m_paint_on_overhangs_only);
        if (ImGui::IsItemHovered())
            m_imgui->tooltip(format_wxstr(_L("Allows painting only on facets selected by: \"%1%\""), m_desc["highlight_by_angle"]),
                             max_tooltip_width);
    }


    ImGui::Separator();
    float position_before_text_y = ImGui::GetCursorPos().y;
    ImGui::AlignTextToFramePadding();
    m_imgui->text(m_desc["highlight_by_angle"]);
    ImGui::AlignTextToFramePadding();
    float position_after_text_y = ImGui::GetCursorPos().y;
    ImGui::SameLine(sliders_left_width);

    float slider_height = m_imgui->get_slider_float_height();
    // Makes slider to be aligned to bottom of the multi-line text.
    float slider_start_position_y = std::max(position_before_text_y, position_after_text_y - slider_height);
    ImGui::SetCursorPosY(slider_start_position_y);

    std::string format_str = std::string("%.f");
    ImGui::PushItemWidth(sliders_width);
    wxString tooltip = _L("Highlight faces according to overhang angle.");
    if (m_imgui->bbl_slider_float_style("##angle_threshold_deg", &m_highlight_by_angle_threshold_deg, 0.f, 90.f, format_str.data(), 1.0f, true, tooltip)) {
        m_parent.set_slope_normal_angle(90.f - m_highlight_by_angle_threshold_deg);
        if (!m_parent.is_using_slope()) {
            m_parent.use_slope(true);
            m_parent.set_as_dirty();
        }
    }
    if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        if (m_support_threshold_angle != 0) {
            wxString str_tooltip = (_L("Auto support threshold angle: ") + std::to_string(m_support_threshold_angle));
            m_imgui->text_colored(ImGuiWrapper::COL_WINDOW_BG, str_tooltip);
        } else {
            wxString s_tooltip = (_L("No auto support"));
            m_imgui->text_colored(ImGuiWrapper::COL_WINDOW_BG, s_tooltip);
        }
        ImGui::EndTooltip();
    }
    ImGui::SameLine(drag_left_width + sliders_left_width);
    ImGui::PushItemWidth(1.5 * slider_icon_width);
    ImGui::BBLDragFloat("##angle_threshold_deg_input", &m_highlight_by_angle_threshold_deg, 0.05f, 0.0f, 0.0f, "%.2f");

    ImGui::Separator();

    if (wxGetApp().get_mode() == comExpertPlus) {
        if (m_imgui->button(_L("Highlight areas for Smart Overhang"))) {
            const auto &config = wxGetApp().preset_bundle->prints.get_edited_preset().config;
            const auto &printer = wxGetApp().preset_bundle->printers.get_edited_preset().config;
            const double nozzle = printer.opt_float("nozzle_diameter", 0);
            const double height = config.opt_float("layer_height");
            const double wall_width = config.get_abs_value("outer_wall_line_width", nozzle);
            const double width = wall_width > 0. ? wall_width : nozzle;
            const double overlap = config.get_abs_value("support_threshold_overlap", width);
            if (height > 0. && width > 0. && std::isfinite(height) && std::isfinite(width) && std::isfinite(overlap)) {
                const double allowable_overhang = width - std::clamp(overlap, 0., width);
                m_highlight_by_angle_threshold_deg = float(std::atan2(height, allowable_overhang) * 180. / M_PI);
                m_parent.set_slope_normal_angle(90.f - m_highlight_by_angle_threshold_deg);
                m_parent.use_slope(true);
                m_parent.set_as_dirty();
            }
        }
        const auto underline = [] {
            const ImVec2 lower = ImGui::GetItemRectMax();
            const ImVec2 upper = ImGui::GetItemRectMin();
            ImGui::GetWindowDrawList()->AddLine(ImVec2(upper.x, lower.y), lower, IM_COL32(209, 50, 50, 255), 2.f);
        };
        underline();

        const bool automatic = m_imgui->button(_L("Suggest a chamfer for an overhang"));
        underline();
        if (m_imgui->button(_L("Add chamfer to painted overhang")) || automatic) {
            auto *plater = wxGetApp().plater();
            const auto *selection = m_c->selection_info();
            ModelObject *object = selection->model_object();
            const int instance = selection->get_active_instance();
            if (object->volumes.size() != 1 || !object->volumes.front()->is_model_part() ||
                m_triangle_selectors.size() != 1 || object->instances.size() != 1 || instance != 0) {
                wxMessageBox(_L("Select one solid part and paint a flat rectangular overhang to add a chamfer."),
                             _L("Smart Overhang"), wxOK | wxICON_INFORMATION, plater);
            } else {
                ModelVolume *volume = object->volumes.front();
                auto painted = m_triangle_selectors.front()->get_facets(EnforcerBlockerType::ENFORCER);
                if (!automatic && painted.indices.empty()) {
                    wxMessageBox(_L("Paint the rectangular underside using the support enforcer before adding a chamfer."),
                                 _L("Smart Overhang"), wxOK | wxICON_INFORMATION, plater);
                } else {
                    wxDialog dialog(plater, wxID_ANY, _L("Smart Overhang"));
                    auto *layout = new wxBoxSizer(wxVERTICAL);
                    auto *fields = new wxFlexGridSizer(2, 8, 12);
                    fields->AddGrowableCol(1);
                    const auto add_field = [&](const wxString &label, double initial_value) {
                        fields->Add(new wxStaticText(&dialog, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
                        auto *entry = new wxTextCtrl(&dialog, wxID_ANY, wxNumberFormatter::ToString(initial_value, 2));
                        fields->Add(entry, 1, wxEXPAND);
                        return entry;
                    };
                    auto *depth_input = add_field(_L("Maximum chamfer depth in millimeters"), 3.);
                    auto *area_input = add_field(_L("Minimum selected area in square millimeters"), 1.);
                    auto *angle_input = add_field(_L("Chamfer angle from the build plate in degrees"),
                        m_highlight_by_angle_threshold_deg > 0.f ? m_highlight_by_angle_threshold_deg : 45.);
                    fields->Add(new wxStaticText(&dialog, wxID_ANY, _L("Chamfer method")), 0, wxALIGN_CENTER_VERTICAL);
                    auto *methods = new wxChoice(&dialog, wxID_ANY);
                    methods->Append(_L("Add material"));
                    methods->Append(_L("Remove material"));
                    methods->Append(_L("Add or remove material"));
                    methods->SetSelection(0);
                    fields->Add(methods, 1, wxEXPAND);
                    layout->Add(fields, 0, wxALL | wxEXPAND, 12);
                    layout->Add(dialog.CreateSeparatedButtonSizer(wxOK | wxCANCEL), 0, wxALL | wxEXPAND, 12);
                    dialog.SetSizerAndFit(layout);
                    dialog.CentreOnParent();

                    double maximum_drop = 0., minimum_area = 0., angle = 0.;
                    if (dialog.ShowModal() == wxID_OK &&
                        wxNumberFormatter::FromString(depth_input->GetValue(), &maximum_drop) &&
                        wxNumberFormatter::FromString(area_input->GetValue(), &minimum_area) &&
                        wxNumberFormatter::FromString(angle_input->GetValue(), &angle)) {
                        const Transform3d transform = object->instances[instance]->get_matrix() * volume->get_matrix();
                        TriangleMesh source(volume->mesh());
                        source.transform(transform, true);
                        TriangleMesh patch(std::move(painted));
                        patch.transform(transform, true);
                        TriangleMesh protected_faces(m_triangle_selectors.front()->get_facets(EnforcerBlockerType::BLOCKER));
                        protected_faces.transform(transform, true);
                        auto candidate = [&] {
                            wxBusyCursor busy;
                            const double radians = angle * M_PI / 180.;
                            constexpr SmartOverhang::ChamferMethod method_values[] = {
                                SmartOverhang::ChamferMethod::Add, SmartOverhang::ChamferMethod::Remove, SmartOverhang::ChamferMethod::Either};
                            const auto method = method_values[std::max(0, methods->GetSelection())];
                            if (automatic) {
                                auto detected = SmartOverhang::detect_rectangular_chamfer(source.its, radians,
                                                                                         maximum_drop, minimum_area, method, &protected_faces.its);
                                if (detected) {
                                    patch = TriangleMesh(std::move(detected->underside));
                                    return std::optional<SmartOverhang::Chamfer>(std::move(detected->chamfer));
                                }
                                return std::optional<SmartOverhang::Chamfer>{};
                            }
                            return SmartOverhang::plan_rectangular_chamfer(source.its, patch.its,
                                                                         radians, maximum_drop, minimum_area, method, &protected_faces.its);
                        }();
                        if (!candidate) {
                            wxMessageBox(automatic ? _L("No compatible rectangular overhang was found.") :
                                         _L("The selected area cannot be chamfered with these settings."),
                                         _L("Smart Overhang"), wxOK | wxICON_INFORMATION, plater);
                        } else if (confirm_overhang_chamfer(plater, *object, transform, !automatic, source.its, patch.its, *candidate)) {
                            TriangleMesh corrected(std::move(candidate->mesh));
                            corrected.transform(transform.inverse(), true);
                            const ObjectID object_id = object->id();
                            const ObjectID volume_id = volume->id();
                            plater->CallAfter([plater, object_id, volume_id, automatic, mesh = std::move(corrected)]() mutable {
                                auto &objects = wxGetApp().model().objects;
                                const auto target = std::find_if(objects.begin(), objects.end(),
                                    [object_id](const ModelObject *item) { return item->id() == object_id; });
                                if (target == objects.end() || (*target)->volumes.size() != 1 ||
                                    (*target)->volumes.front()->id() != volume_id)
                                    return;
                                plater->take_snapshot(automatic ? _u8L("Suggest a chamfer for an overhang") :
                                                                         _u8L("Add chamfer to painted overhang"));
                                ModelVolume *part = (*target)->volumes.front();
                                const auto painting = part->save_painting();
                                plater->canvas3D()->get_gizmos_manager().reset_all_states();
                                part->set_mesh(std::move(mesh));
                                part->restore_painting(painting);
                                // The enforcer marks identify the edited underside. Keep the other painting.
                                if (!automatic) {
                                    EnforcerBlockerStateMap state_map;
                                    for (size_t i = 0; i < state_map.size(); ++i)
                                        state_map[i] = static_cast<EnforcerBlockerType>(i);
                                    state_map[size_t(EnforcerBlockerType::ENFORCER)] = EnforcerBlockerType::NONE;
                                    part->supported_facets.remap_states(*part, state_map);
                                }
                                part->calculate_convex_hull();
                                part->invalidate_convex_hull_2d();
                                part->set_new_unique_id();
                                (*target)->invalidate_bounding_box();
                                plater->changed_mesh(int(target - objects.begin()));
                            });
                        }
                    }
                }
            }
        }
        underline();
    }

    render_tooltip_button(x, y);

    ImGui::SameLine();
    m_imgui->disabled_begin(m_c->selection_info()->model_object()->is_fdm_support_painted() == false);
    if (m_imgui->button(m_desc.at("remove_all"))) {
        Plater::TakeSnapshot snapshot(wxGetApp().plater(), "Reset selection", UndoRedo::SnapshotType::GizmoAction);
        ModelObject *        mo  = m_c->selection_info()->model_object();
        int                  idx = -1;
        for (ModelVolume *mv : mo->volumes)
            if (mv->is_model_part()) {
                ++idx;
                m_triangle_selectors[idx]->reset();
                m_triangle_selectors[idx]->request_update_render_data(true);
            }

        update_model_object();
        m_parent.set_as_dirty();
    }
    m_imgui->disabled_end();

    ImGui::SameLine();
    GLGizmoUtils::begin_right_aligned_buttons({_L("Done")});
    if (m_imgui->button(_L("Done"))) {
        m_parent.reset_all_gizmos();
    }

    GizmoImguiEnd();

    // BBS
    ImGui::PopStyleVar(1); // ImGuiStyleVar_FramePadding
    ImGuiWrapper::pop_toolbar_style();
}

void GLGizmoFdmSupports::tool_changed(wchar_t old_tool, wchar_t new_tool)
{
    if ((old_tool == ImGui::GapFillIcon && new_tool == ImGui::GapFillIcon) ||
        (old_tool != ImGui::GapFillIcon && new_tool != ImGui::GapFillIcon))
        return;

    for (auto& selector_ptr : m_triangle_selectors) {
        TriangleSelectorPatch* tsp = dynamic_cast<TriangleSelectorPatch*>(selector_ptr.get());
        tsp->set_filter_state(new_tool == ImGui::GapFillIcon);
    }
}

void GLGizmoFdmSupports::render_tooltip_button(float x, float y) {
    auto get_shortcuts = [this]() -> std::vector<std::pair<wxString, wxString>> {
        switch (m_current_tool) {
            case ImGui::CircleButtonIcon:
            case ImGui::SphereButtonIcon:
                return m_shortcuts_brush;
            case ImGui::FillButtonIcon:
                return m_shortcuts_bucket_fill;
            case ImGui::GapFillIcon:
                return m_shortcuts_gap_fill;
            default:
                return {};
        }
    };
    
    GLGizmoUtils::render_tooltip_button(m_imgui, m_parent, get_shortcuts(), x, y);
}

// BBS
int GLGizmoFdmSupports::get_selection_support_threshold_angle()
{
    auto sel_info = m_c->selection_info();
    if (sel_info == nullptr)
        return -1;

    const DynamicPrintConfig& obj_cfg = sel_info->model_object()->config.get();
    const DynamicPrintConfig& glb_cfg = wxGetApp().preset_bundle->prints.get_edited_preset().config;
    bool enable_support = obj_cfg.option("enable_support") ? obj_cfg.opt_bool("enable_support") : glb_cfg.opt_bool("enable_support");
    SupportType support_type = obj_cfg.option("support_type") ? obj_cfg.opt_enum<SupportType>("support_type") : glb_cfg.opt_enum<SupportType>("support_type");
    int support_threshold_angle = obj_cfg.option("support_threshold_angle") ? obj_cfg.opt_int("support_threshold_angle") : glb_cfg.opt_int("support_threshold_angle");

    bool auto_support = enable_support && is_auto(support_type);
    return auto_support ? support_threshold_angle : 0;
}

void GLGizmoFdmSupports::select_facets_by_angle(float threshold_deg, bool block)
{
    float threshold = (float(M_PI)/180.f)*threshold_deg;
    const Selection& selection = m_parent.get_selection();
    const ModelObject* mo = m_c->selection_info()->model_object();
    const ModelInstance* mi = mo->instances[selection.get_instance_idx()];

    // Compute gravity direction accounting for build plate tilt
    const Vec3d up_dir      = build_plate_tilt_up_direction();
    const bool  has_tilt    = up_dir != Vec3d::UnitZ();
    const Vec3d gravity_dir = -up_dir;

    int mesh_id = -1;
    for (const ModelVolume* mv : mo->volumes) {
        if (! mv->is_model_part())
            continue;

        ++mesh_id;

        const Transform3d trafo_matrix = mi->get_matrix_no_offset() * mv->get_matrix_no_offset();
        Vec3f down  = (trafo_matrix.inverse() * gravity_dir).cast<float>().normalized();
        float dot_limit;
        if (!has_tilt) {
            // Exact upstream computation: threshold derived from a tilted limit
            // vector transformed into mesh space, so non-uniform/mirror/shear
            // transforms behave identically to upstream.
            Vec3f limit = (trafo_matrix.inverse() * Vec3d(std::sin(threshold), 0, -std::cos(threshold))).cast<float>().normalized();
            dot_limit = limit.dot(down);
        } else {
            dot_limit = std::cos(threshold);
        }

        // Now calculate dot product of vert_direction and facets' normals.
        int idx = 0;
        const indexed_triangle_set &its = mv->mesh().its;
        for (const stl_triangle_vertex_indices &face : its.indices) {
            if (its_face_normal(its, face).dot(down) > dot_limit) {
                m_triangle_selectors[mesh_id]->set_facet(idx, block ? EnforcerBlockerType::BLOCKER : EnforcerBlockerType::ENFORCER);
                m_triangle_selectors.back()->request_update_render_data();
            }
            ++ idx;
        }
    }

    Plater::TakeSnapshot snapshot(wxGetApp().plater(), block ? "Block supports by angle"
                                                    : "Add supports by angle");
    update_model_object();
    m_parent.set_as_dirty();
}

//BBS: remove const
void GLGizmoFdmSupports::update_model_object()
{
    bool updated = false;
    ModelObject* mo = m_c->selection_info()->model_object();
    int idx = -1;
    for (ModelVolume* mv : mo->volumes) {
        if (! mv->is_model_part())
            continue;
        ++idx;
        updated |= mv->supported_facets.set(*m_triangle_selectors[idx].get());
    }

    if (updated) {
        const ModelObjectPtrs& mos = wxGetApp().model().objects;
        wxGetApp().obj_list()->update_info_items(std::find(mos.begin(), mos.end(), mo) - mos.begin());

        m_parent.post_event(SimpleEvent(EVT_GLCANVAS_SCHEDULE_BACKGROUND_PROCESS));
    }

    //BBS: invalid volume_support status
    invalid_support_volumes(true);
}

//BBS
void GLGizmoFdmSupports::update_from_model_object(bool first_update)
{
    wxBusyCursor wait;

    const ModelObject* mo = m_c->selection_info()->model_object();
    m_triangle_selectors.clear();
    //BBS: add timestamp logic
    m_volume_timestamps.clear();

    int volume_id = -1;
    std::vector<ColorRGBA> ebt_colors;
    ebt_colors.push_back(GLVolume::NEUTRAL_COLOR);
    ebt_colors.push_back(TriangleSelectorGUI::enforcers_color);
    ebt_colors.push_back(TriangleSelectorGUI::blockers_color);
    for (const ModelVolume* mv : mo->volumes) {
        if (! mv->is_model_part())
            continue;

        ++volume_id;

        // This mesh does not account for the possible Z up SLA offset.
        const TriangleMesh* mesh = &mv->mesh();
        m_triangle_selectors.emplace_back(std::make_unique<TriangleSelectorPatch>(*mesh, ebt_colors));
        // Reset of TriangleSelector is done inside TriangleSelectorGUI's constructor, so we don't need it to perform it again in deserialize().
        // The colour table has NONE/ENFORCER/BLOCKER only: a higher state in the file is reset to NONE.
        m_triangle_selectors.back()->deserialize(mv->supported_facets.get_data(), false, EnforcerBlockerType::BLOCKER);
        m_triangle_selectors.back()->request_update_render_data();

        //BBS: add timestamp logic
        m_volume_timestamps.emplace_back(mv->supported_facets.timestamp());
    }

    //BBS: invalid volume_support status
    invalid_support_volumes(true);
}

PainterGizmoType GLGizmoFdmSupports::get_painter_type() const
{
    return PainterGizmoType::FDM_SUPPORTS;
}

wxString GLGizmoFdmSupports::handle_snapshot_action_name(bool shift_down, GLGizmoPainterBase::Button button_down) const
{
    // BBS remove _L()
    wxString action_name;
    if (shift_down)
        action_name = ("Unselect all");
    else {
        if (button_down == Button::Left)
            action_name = ("Enforce supports");
        else
            action_name = ("Block supports");
    }
    return action_name;
}

//BBS
void GLGizmoFdmSupports::init_print_instance()
{
    const PrintObject* print_object = NULL;
    PrintInstance print_instance = { 0 };
    const Print *print = m_parent.fff_print();

    if (!m_c->selection_info() || (m_print_instance.print_object))
    {
        //no selection or already got a print instance before
        return;
    }
    const ModelObject* model_object = m_c->selection_info()->model_object();
    int instance_index = m_c->selection_info()->get_active_instance();
    const ModelInstance* model_instance = model_object->instances[instance_index];

    //check the print
    if (!print)
    {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",print invalid\n";
        return;
    }

    for (const PrintObject* object : print->objects())
    {
        if (object->model_object()->id() == model_object->id())
        {
            BOOST_LOG_TRIVIAL(trace) << __FUNCTION__ << ",found a PrintObject, id is" << model_object->id().id;
            print_object = object;
            break;
        }
    }

    //check the pring object
    if (!print_object)
    {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",can not find a PrintObject\n";
        return;
    }

    //find the print instance
    for (const PrintInstance &instance : print_object->instances())
    {
        if (instance.model_instance->id() == model_instance->id())
        {
            BOOST_LOG_TRIVIAL(trace) << __FUNCTION__ << ",found a PrintInstance, id is" << model_instance->id().id;
            m_print_instance = instance;
            break;
        }
    }

    //check the pring object
    if (!m_print_instance.print_object)
    {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",can not find a PrintInstance\n";
        return;
    }

    const PrintObjectConfig& config = m_print_instance.print_object->config();
    m_angle_threshold_deg = config.support_angle;
    m_is_tree_support = config.enable_support.value && is_tree(config.support_type.value);
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",get support_angle "<< m_angle_threshold_deg<<", is_tree "<<m_is_tree_support;

    return;
}

void GLGizmoFdmSupports::invalid_support_volumes(bool invalid_step)
{
    std::unique_lock<std::mutex> lck(m_mutex);
    m_volume_valid = false;

    if ((invalid_step) && (m_edit_state == state_generating) && m_print_instance.print_object)
    {
        Print *print = m_print_instance.print_object->print();
        if (print) {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "cancel the print";
            print->cancel();
        }
    }
    m_edit_state = state_idle;
    lck.unlock();

    return;
}

bool GLGizmoFdmSupports::need_regenerate_support_volumes()
{
    if (!m_support_volume)
        return true;

    const ModelObject* mo = m_c->selection_info()->model_object();

    if (m_object_id != m_print_instance.print_object->id().id)
    {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",object_id changed from " << m_object_id << " to " << m_print_instance.print_object->id().id << ", need to regenerate";
        return true;
    }

    int volume_id = -1;
    for (const ModelVolume* mv : mo->volumes) {
        if (! mv->is_model_part())
            continue;

        ++volume_id;
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",volume_id "<<volume_id<<", record_timestamp "<< m_volume_timestamps[volume_id]
                <<", current_timestamp "<<mv->supported_facets.timestamp();
        if (m_volume_timestamps[volume_id] != mv->supported_facets.timestamp())
        {
            return true;
        }
    }

    return false;
}

void GLGizmoFdmSupports::update_support_volumes()
{
    //PrintInstance m_print_instance = get_current_print_instance();

    if ((!m_print_instance.print_object))
    {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",invalid param, m_volume_ready="<< m_volume_ready;
        return;
    }

    if (m_volume_valid || !need_regenerate_support_volumes())
    {
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",no need to regenerate support volume, return directly";

        std::unique_lock<std::mutex> lck(m_mutex);
        m_volume_ready = true;
        m_volume_valid = true;
        m_edit_state = state_ready;
        lck.unlock();
        return;
    }

    //generate_support_preview in async mode
    std::unique_lock<std::mutex> lck(m_mutex);
    m_volume_ready = false;
    //destroy previous support volume
    if (m_support_volume)
    {
        delete m_support_volume;
        m_support_volume = NULL;
    }
    lck.unlock();

    if (m_thread.joinable()) {
        //join the thread in ui thread
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "try to join thread for 100 ms";
        auto ret = m_thread.try_join_for(boost::chrono::milliseconds(100));
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << "join thread returns "<<ret;
    }
    m_cancel = false;
    m_thread = create_thread([this]{this->run_thread();});
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",created thread to generate support volumes";
    return;
}

void GLGizmoFdmSupports::run_thread()
{
    try {
        Print *print = m_print_instance.print_object->print();

        print->restart();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",before generate_support_preview";
        m_print_instance.print_object->generate_support_preview();
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",after generate_support_preview";

        if (m_cancel)
        {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", cancelled";
            goto _finished;
        }

        std::unique_lock<std::mutex> lck(m_mutex);
        m_support_volume = new GLVolume(0.5f, 0.5f, 0.5f, 0.5f);
        //m_support_volume->is_support_part = true;
        m_support_volume->force_native_color = true;
        m_support_volume->set_render_color();
        lck.unlock();

        auto record_timestamp = [this]()
        {
            const ModelObject* mo = m_c->selection_info()->model_object();

            int volume_id = -1;
            for (const ModelVolume* mv : mo->volumes) {
                if (!mv->is_model_part())
                    continue;

                ++volume_id;
                m_volume_timestamps[volume_id] = mv->supported_facets.timestamp();
            }
        };

        if (m_cancel)
        {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", cancelled";
            goto _finished;
        }

        if (!m_print_instance.print_object->support_layers().size())
        {
            BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",no support layer found, update status to 100%\n";
            print->set_status(100, L("Support generated"));
            goto _finished;
        }
        GLModel::Geometry init_data;
        init_data.format = { GLModel::Geometry::EPrimitiveType::Triangles, GLModel::Geometry::EVertexLayout::P3N3 };
        for (const SupportLayer *support_layer : m_print_instance.print_object->support_layers())
        {
            for (const ExtrusionEntity *extrusion_entity : support_layer->support_fills.entities)
            {
                _3DScene::extrusionentity_to_verts(extrusion_entity, float(support_layer->print_z), m_print_instance.shift, init_data);
            }
        }
        m_support_volume->model.init_from(std::move(init_data));
        BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", finished extrusionentity_to_verts, update status to 100%";
        print->set_status(100, L("Support generated"));
        
        record_timestamp();
    }
    catch (...) {
        BOOST_LOG_TRIVIAL(error) << __FUNCTION__ << ",exception catched, mostly cancelling from gui!";
        //wxTheApp->OnUnhandledException();
    }

_finished:
    std::unique_lock<std::mutex> lck(m_mutex);
    if (m_edit_state == state_generating)
        m_edit_state = state_ready;

    lck.unlock();
    m_parent.set_as_dirty();
    m_parent.post_event(SimpleEvent(wxEVT_PAINT));
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ", finished all";
    return;
}

void GLGizmoFdmSupports::generate_support_volume()
{
    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",before finalize_geometry";

    std::unique_lock<std::mutex> lck(m_mutex);
    m_volume_ready = true;
    m_volume_valid = true;
    m_object_id = m_print_instance.print_object->id().id;
    lck.unlock();

    BOOST_LOG_TRIVIAL(info) << __FUNCTION__ << ",finished finalize_geometry";
}

} // namespace Slic3r::GUI
