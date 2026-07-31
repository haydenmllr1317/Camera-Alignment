#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <cctype>
#include <string>
#include <vector>

namespace fs = std::filesystem;

struct FileSummary
{
    std::string fileName;
    double averageResettleTimeSeconds = 0.0;
    int sampleCount = 0;
};

bool hasCsvExtension(const fs::path& path)
{
    return path.has_extension() && path.extension() == ".csv";
}

bool looksLikeSettleLog(const fs::path& path)
{
    const std::string name = path.filename().string();
    return name.find("settle_events_log") != std::string::npos;
}

std::vector<std::string> splitCsvRow(const std::string& line)
{
    std::stringstream row(line);
    std::string cell;
    std::vector<std::string> columns;
    while (std::getline(row, cell, ','))
    {
        columns.push_back(cell);
    }
    return columns;
}

std::string normalizeHeader(std::string value)
{
    if (!value.empty() && static_cast<unsigned char>(value[0]) == 0xEF)
    {
        if (value.size() >= 3 &&
            static_cast<unsigned char>(value[1]) == 0xBB &&
            static_cast<unsigned char>(value[2]) == 0xBF)
        {
            value.erase(0, 3);
        }
    }

    std::string out;
    out.reserve(value.size());
    for (char ch : value)
    {
        if (std::isspace(static_cast<unsigned char>(ch)) || ch == '"')
        {
            continue;
        }
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return out;
}

fs::path resolveLogsDir(int argc, char* argv[])
{
    if (argc <= 1)
    {
        return fs::path("output/logs");
    }

    const std::string arg = argv[1];
    if (arg == "X" || arg == "x" || arg == "outputX")
    {
        return fs::path("outputX/logs");
    }
    if (arg == "Y" || arg == "y" || arg == "outputY")
    {
        return fs::path("outputY/logs");
    }

    // Fallback: treat the argument as an explicit logs directory path.
    return fs::path(arg);
}

bool parseAverageResettleTime(const fs::path& filePath, FileSummary& summary)
{
    std::ifstream input(filePath);
    if (!input.is_open())
    {
        std::cout << "Warning: could not open " << filePath.string() << "\n";
        return false;
    }

    std::string line;
    if (!std::getline(input, line))
    {
        return false;
    }

    const std::vector<std::string> headers = splitCsvRow(line);
    const std::string wanted = "resettletimeseconds";
    int resettleColumnIdx = -1;
    for (size_t i = 0; i < headers.size(); i++)
    {
        if (normalizeHeader(headers[i]) == wanted)
        {
            resettleColumnIdx = static_cast<int>(i);
            break;
        }
    }

    if (resettleColumnIdx < 0)
    {
        std::cout << "Warning: missing resettleTimeSeconds header in "
                  << filePath.filename().string() << "\n";
        return false;
    }

    double total = 0.0;
    int count = 0;

    while (std::getline(input, line))
    {
        if (line.empty())
        {
            continue;
        }

        const std::vector<std::string> columns = splitCsvRow(line);

        if (columns.size() <= static_cast<size_t>(resettleColumnIdx))
        {
            continue;
        }

        try
        {
            total += std::stod(columns[resettleColumnIdx]);
            count++;
        }
        catch (...)
        {
            std::cout << "Warning: skipping malformed row in " << filePath.filename().string() << "\n";
        }
    }

    if (count == 0)
    {
        return false;
    }

    summary.fileName = filePath.filename().string();
    summary.averageResettleTimeSeconds = total / static_cast<double>(count);
    summary.sampleCount = count;
    return true;
}

int main(int argc, char* argv[])
{
    fs::path logsDir = resolveLogsDir(argc, argv);

    if (!fs::exists(logsDir) || !fs::is_directory(logsDir))
    {
        std::cerr << "Logs directory not found: " << logsDir.string() << "\n";
        std::cerr << "Usage: SettleLogSummary [X|Y|<logs-directory>]\n";
        return 1;
    }

    std::cout << "Reading settle logs from: " << logsDir.string() << "\n";

    std::vector<FileSummary> summaries;
    for (const auto& entry : fs::directory_iterator(logsDir))
    {
        if (!entry.is_regular_file())
        {
            continue;
        }

        const fs::path& path = entry.path();
        if (!hasCsvExtension(path) || !looksLikeSettleLog(path))
        {
            continue;
        }

        FileSummary summary;
        if (parseAverageResettleTime(path, summary))
        {
            summaries.push_back(summary);
        }
    }

    std::sort(summaries.begin(), summaries.end(), [](const FileSummary& left, const FileSummary& right)
    {
        if (left.averageResettleTimeSeconds == right.averageResettleTimeSeconds)
        {
            return left.fileName < right.fileName;
        }
        return left.averageResettleTimeSeconds < right.averageResettleTimeSeconds;
    });

    if (summaries.empty())
    {
        std::cout << "No settle-event CSV files with resettle data were found in "
                  << logsDir.string() << "\n";
        return 0;
    }

    std::cout << "Average resettleTimeSeconds by file (ascending):\n";
    for (const FileSummary& summary : summaries)
    {
        std::cout << std::fixed << std::setprecision(6)
                  << summary.averageResettleTimeSeconds << " s"
                  << "  (n=" << summary.sampleCount << ")  "
                  << summary.fileName << "\n";
    }

    return 0;
}