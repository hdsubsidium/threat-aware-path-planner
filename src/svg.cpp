#include "tapp/svg.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>

namespace tapp {
namespace {

std::string escape_xml(const std::string& text) {
    std::string out;
    out.reserve(text.size());
    for (char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default: out += c; break;
        }
    }
    return out;
}

std::string fmt(double value, int precision = 2) {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

// A round tick spacing (1, 2, 5 * 10^n) that keeps labels from crowding.
double nice_step(double world_span, double target_divisions) {
    const double raw = world_span / std::max(1.0, target_divisions);
    const double magnitude = std::pow(10.0, std::floor(std::log10(std::max(raw, 1e-9))));
    const double candidates[3] = {1.0, 2.0, 5.0};
    for (double c : candidates) {
        if (c * magnitude >= raw) {
            return c * magnitude;
        }
    }
    return 10.0 * magnitude;
}

}  // namespace

std::string format_weight(double value) {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::defaultfloat << std::setprecision(6) << value;
    return stream.str();
}

void write_svg(std::ostream& out, const GridMap& map, const ThreatField& field,
               const std::vector<PathLayer>& layers, const SvgOptions& options) {
    const double cell = map.cell_size();
    const double world_w = static_cast<double>(map.width()) * cell;
    const double world_h = static_cast<double>(map.height()) * cell;

    out.imbue(std::locale::classic());

    if (world_w <= 0.0 || world_h <= 0.0) {
        out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"100\" height=\"40\">"
            << "<text x=\"6\" y=\"22\" font-size=\"12\">empty map</text></svg>\n";
        return;
    }

    const double margin = options.margin_px;
    const double total_w = std::max(320.0, options.width_px);
    const double top = 66.0;
    const double plot_w = total_w - 2.0 * margin;
    const double scale = plot_w / world_w;
    const double plot_h = world_h * scale;
    const double total_h = top + plot_h + 86.0;

    const Vec2 origin = map.origin();
    auto px = [&](double x) { return margin + (x - origin.x) * scale; };
    auto py = [&](double y) { return top + (world_h - (y - origin.y)) * scale; };

    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << fmt(total_w, 0) << "\" height=\""
        << fmt(total_h, 0) << "\" viewBox=\"0 0 " << fmt(total_w, 0) << " " << fmt(total_h, 0)
        << "\" font-family=\"Helvetica, Arial, sans-serif\">\n";
    out << "<rect width=\"100%\" height=\"100%\" fill=\"#fbfbf7\"/>\n";

    // Threat rings: radial gradients approximate the cosine falloff; the dashed
    // outline marks the exact zero-influence radius.
    out << "<defs>\n";
    for (std::size_t i = 0; i < field.zones().size(); ++i) {
        const double peak = std::clamp(field.zones()[i].peak, 0.0, 1.5);
        out << "  <radialGradient id=\"zone" << i << "\">\n"
            << "    <stop offset=\"0\" stop-color=\"#d73027\" stop-opacity=\""
            << fmt(std::min(0.72, 0.18 + 0.42 * peak)) << "\"/>\n"
            << "    <stop offset=\"0.55\" stop-color=\"#fdae61\" stop-opacity=\"0.22\"/>\n"
            << "    <stop offset=\"1\" stop-color=\"#fee090\" stop-opacity=\"0\"/>\n"
            << "  </radialGradient>\n";
    }
    out << "  <pattern id=\"hatch\" width=\"7\" height=\"7\" patternUnits=\"userSpaceOnUse\""
           " patternTransform=\"rotate(45)\">\n"
           "    <line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"7\" stroke=\"#555555\""
           " stroke-width=\"1.2\" opacity=\"0.45\"/>\n"
           "  </pattern>\n";
    out << "</defs>\n";

    out << "<rect x=\"" << fmt(margin) << "\" y=\"" << fmt(top) << "\" width=\"" << fmt(plot_w)
        << "\" height=\"" << fmt(plot_h) << "\" fill=\"#f3f5f0\" stroke=\"#b9c0b4\"/>\n";

    for (std::size_t i = 0; i < field.zones().size(); ++i) {
        const ThreatZone& zone = field.zones()[i];
        out << "<circle cx=\"" << fmt(px(zone.center.x)) << "\" cy=\"" << fmt(py(zone.center.y))
            << "\" r=\"" << fmt(zone.radius * scale) << "\" fill=\"url(#zone" << i << ")\"/>\n";
        out << "<circle cx=\"" << fmt(px(zone.center.x)) << "\" cy=\"" << fmt(py(zone.center.y))
            << "\" r=\"" << fmt(zone.radius * scale)
            << "\" fill=\"none\" stroke=\"#b2182b\" stroke-opacity=\"0.45\""
               " stroke-width=\"1\" stroke-dasharray=\"4 4\"/>\n";
    }

    for (const auto& zone : field.no_fly_zones()) {
        const auto& vertices = zone.polygon.vertices();
        if (vertices.size() < 3) {
            continue;
        }
        out << "<polygon points=\"";
        double cx = 0.0;
        double cy = 0.0;
        for (const Vec2& v : vertices) {
            out << fmt(px(v.x)) << "," << fmt(py(v.y)) << " ";
            cx += v.x;
            cy += v.y;
        }
        cx /= static_cast<double>(vertices.size());
        cy /= static_cast<double>(vertices.size());
        out << "\" fill=\"url(#hatch)\" stroke=\"#3f3f3f\" stroke-width=\"1.2\"/>\n";
        out << "<text x=\"" << fmt(px(cx)) << "\" y=\"" << fmt(py(cy) + 3)
            << "\" font-size=\"9\" fill=\"#333333\" text-anchor=\"middle\">"
            << escape_xml(zone.name.empty() ? "NO-FLY" : zone.name) << "</text>\n";
    }

    // Metric grid and tick labels.
    const double step = nice_step(std::max(world_w, world_h), 8.0);
    out << "<g stroke=\"#1b1b1b\" stroke-opacity=\"0.07\" stroke-width=\"1\">\n";
    for (double x = step; x < world_w - 1e-9; x += step) {
        out << "<line x1=\"" << fmt(px(origin.x + x)) << "\" y1=\"" << fmt(top) << "\" x2=\""
            << fmt(px(origin.x + x)) << "\" y2=\"" << fmt(top + plot_h) << "\"/>\n";
    }
    for (double y = step; y < world_h - 1e-9; y += step) {
        out << "<line x1=\"" << fmt(margin) << "\" y1=\"" << fmt(py(origin.y + y)) << "\" x2=\""
            << fmt(margin + plot_w) << "\" y2=\"" << fmt(py(origin.y + y)) << "\"/>\n";
    }
    out << "</g>\n";

    out << "<g font-size=\"10\" fill=\"#6f6f6f\">\n";
    for (double x = 0.0; x <= world_w + 1e-9; x += step) {
        out << "<text x=\"" << fmt(px(origin.x + x)) << "\" y=\"" << fmt(top + plot_h + 14)
            << "\" text-anchor=\"middle\">" << fmt(origin.x + x, 0) << "</text>\n";
    }
    for (double y = 0.0; y <= world_h + 1e-9; y += step) {
        out << "<text x=\"" << fmt(margin - 6) << "\" y=\"" << fmt(py(origin.y + y) + 3)
            << "\" text-anchor=\"end\">" << fmt(origin.y + y, 0) << "</text>\n";
    }
    out << "</g>\n";

    for (const auto& layer : layers) {
        if (layer.path.points.size() < 2) {
            continue;
        }
        out << "<polyline fill=\"none\" stroke=\"" << escape_xml(layer.color)
            << "\" stroke-width=\"" << fmt(layer.width) << "\" stroke-linejoin=\"round\""
            << " stroke-linecap=\"round\"";
        if (layer.dashed) {
            out << " stroke-dasharray=\"7 5\"";
        }
        out << " points=\"";
        for (const Vec2& p : layer.path.points) {
            out << fmt(px(p.x)) << "," << fmt(py(p.y)) << " ";
        }
        out << "\"/>\n";
    }

    auto marker = [&](Vec2 p, const char* fill, const char* label) {
        out << "<circle cx=\"" << fmt(px(p.x)) << "\" cy=\"" << fmt(py(p.y))
            << "\" r=\"6\" fill=\"" << fill << "\" stroke=\"#ffffff\" stroke-width=\"2\"/>\n";
        out << "<text x=\"" << fmt(px(p.x)) << "\" y=\"" << fmt(py(p.y) + 3.2)
            << "\" font-size=\"8\" font-weight=\"bold\" fill=\"#ffffff\""
               " text-anchor=\"middle\">"
            << label << "</text>\n";
    };
    if (!layers.empty() && !layers.front().path.points.empty()) {
        marker(layers.front().path.points.front(), "#1a9850", "S");
        marker(layers.front().path.points.back(), "#d62728", "G");
    }

    // Legend.
    if (!layers.empty()) {
        const double box_x = margin + 12.0;
        const double box_y = top + 12.0;
        const double box_w = 246.0;
        const double box_h = 14.0 + 19.0 * static_cast<double>(layers.size());
        out << "<rect x=\"" << fmt(box_x) << "\" y=\"" << fmt(box_y) << "\" width=\"" << fmt(box_w)
            << "\" height=\"" << fmt(box_h)
            << "\" fill=\"#ffffff\" fill-opacity=\"0.88\" stroke=\"#d0d0c8\" rx=\"3\"/>\n";
        for (std::size_t i = 0; i < layers.size(); ++i) {
            const double line_y = box_y + 18.0 + 19.0 * static_cast<double>(i);
            out << "<line x1=\"" << fmt(box_x + 10) << "\" y1=\"" << fmt(line_y) << "\" x2=\""
                << fmt(box_x + 40) << "\" y2=\"" << fmt(line_y) << "\" stroke=\""
                << escape_xml(layers[i].color) << "\" stroke-width=\"" << fmt(layers[i].width)
                << "\"";
            if (layers[i].dashed) {
                out << " stroke-dasharray=\"6 4\"";
            }
            out << "/>\n";
            out << "<text x=\"" << fmt(box_x + 48) << "\" y=\"" << fmt(line_y + 3.5)
                << "\" font-size=\"11\" fill=\"#333333\">" << escape_xml(layers[i].label)
                << "</text>\n";
        }
    }

    // Scale bar.
    const double bar_m = nice_step(world_w, 5.0);
    const double bar_px = bar_m * scale;
    const double bar_y = top + plot_h + 48.0;
    out << "<g stroke=\"#333333\" stroke-width=\"2\">\n"
        << "<line x1=\"" << fmt(margin) << "\" y1=\"" << fmt(bar_y) << "\" x2=\""
        << fmt(margin + bar_px) << "\" y2=\"" << fmt(bar_y) << "\"/>\n"
        << "<line x1=\"" << fmt(margin) << "\" y1=\"" << fmt(bar_y - 5) << "\" x2=\""
        << fmt(margin) << "\" y2=\"" << fmt(bar_y + 5) << "\"/>\n"
        << "<line x1=\"" << fmt(margin + bar_px) << "\" y1=\"" << fmt(bar_y - 5) << "\" x2=\""
        << fmt(margin + bar_px) << "\" y2=\"" << fmt(bar_y + 5) << "\"/>\n"
        << "</g>\n";
    out << "<text x=\"" << fmt(margin + bar_px + 8) << "\" y=\"" << fmt(bar_y + 4)
        << "\" font-size=\"11\" fill=\"#333333\">" << fmt(bar_m, 0) << " m</text>\n";

    out << "<text x=\"" << fmt(margin) << "\" y=\"28\" font-size=\"18\" font-weight=\"bold\""
           " fill=\"#1a1a1a\">"
        << escape_xml(options.title.empty() ? "Threat-aware route plan" : options.title)
        << "</text>\n";
    if (!options.subtitle.empty()) {
        out << "<text x=\"" << fmt(margin) << "\" y=\"48\" font-size=\"12\" fill=\"#5c5c5c\">"
            << escape_xml(options.subtitle) << "</text>\n";
    }

    out << "<text x=\"" << fmt(margin + plot_w) << "\" y=\"" << fmt(total_h - 14)
        << "\" font-size=\"10\" fill=\"#8a8a8a\" text-anchor=\"end\">"
           "threat-aware-path-planner</text>\n";
    out << "</svg>\n";
}

std::string render_svg(const GridMap& map, const ThreatField& field,
                       const std::vector<PathLayer>& layers, const SvgOptions& options) {
    std::ostringstream stream;
    write_svg(stream, map, field, layers, options);
    return stream.str();
}

}  // namespace tapp
