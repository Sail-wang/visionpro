#include "server/process_supervisor.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace pv::server
{
    ProcessSupervisor::ProcessSupervisor(Options opt) : opt_(std::move(opt)) {}
    ProcessSupervisor::~ProcessSupervisor()
    {
        stopAll();
    }

    std::string ProcessSupervisor::exePath(const std::string &exe) const
    {
        std::string name = exe;
#ifdef _WIN32
        if (name.size() < 4 || name.substr(name.size() - 4) != ".exe")
            name += ".exe";
        std::string dir = opt_.exe_dir;
        if (dir.empty())
        {
            char buf[MAX_PATH] = {0};
            GetModuleFileNameA(nullptr, buf, MAX_PATH);
            dir = std::filesystem::path(buf).parent_path().string();
        }
        return (fs::path(dir) / name).string();
#else
        if (!opt_.exe_dir.empty())
            return (fs::path(opt_.exe_dir) / name).string();
        std::error_code ec;
        const auto self = fs::read_symlink("/proc/self/exe", ec);
        const fs::path dir = ec ? fs::current_path() : self.parent_path();
        return (dir / name).string();
#endif
    }

    void ProcessSupervisor::addProcess(const std::string &name, const std::string &exe, const std::string &args, bool enabled)
    {
        auto p = std::make_shared<SupervisedProcess>();
        p->name = name;
        p->exe = exe;
        p->args = args;
        p->enabled = enabled;
        std::lock_guard<std::mutex> lk(mtx_);
        procs_[name] = p;
    }

    bool ProcessSupervisor::spawnOne(SupervisedProcess &p)
    {
        const std::string full = exePath(p.exe);
        if (!fs::exists(full))
        {
            std::cerr << "[server] missing executable: " << full << std::endl;
            return false;
        }
        fs::create_directories(opt_.log_dir);
        const std::string log = (fs::path(opt_.log_dir) / (p.name + ".log")).string();
#ifdef _WIN32
        std::string cmd = "\"" + full + "\" " + p.args;
        if (!opt_.config_path.empty()) cmd += " --config \"" + opt_.config_path + "\"";
        if (!opt_.zenoh_connect.empty()) cmd += " --connect " + opt_.zenoh_connect;
        SECURITY_ATTRIBUTES sa{sizeof(sa), nullptr, TRUE};
        HANDLE out = CreateFileA(log.c_str(), FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_WRITE, &sa, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        STARTUPINFOA si{};
        si.cb = sizeof(si);
        si.dwFlags = STARTF_USESTDHANDLES;
        si.hStdOutput = out;
        si.hStdError = out;
        si.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
        PROCESS_INFORMATION pi{};
        std::vector<char> buf(cmd.begin(), cmd.end());
        buf.push_back('\0');
        const BOOL ok = CreateProcessA(nullptr, buf.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi);
        CloseHandle(out);
        if (!ok)
        {
            std::cerr << "[server] CreateProcess failed for " << p.name << " (" << GetLastError() << ")" << std::endl;
            return false;
        }
        HANDLE job = CreateJobObjectA(nullptr, nullptr);
        if (job)
        {
            JOBOBJECT_EXTENDED_LIMIT_INFORMATION jeli{};
            jeli.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
            SetInformationJobObject(job, JobObjectExtendedLimitInformation, &jeli, sizeof(jeli));
            AssignProcessToJobObject(job, pi.hProcess);
        }
        CloseHandle(pi.hThread);
        p.handle = pi.hProcess;
        p.job = job;
        p.pid = static_cast<int>(pi.dwProcessId);
#else
        std::vector<std::string> argv = {full};
        // 简单按空格切 args（本项目的参数不含空格）
        std::istringstream ss(p.args);
        std::string tok;
        while (ss >> tok) argv.push_back(tok);
        if (!opt_.config_path.empty()) { argv.push_back("--config"); argv.push_back(opt_.config_path); }
        if (!opt_.zenoh_connect.empty()) { argv.push_back("--connect"); argv.push_back(opt_.zenoh_connect); }
        std::vector<char *> av;
        for (auto &a : argv) av.push_back(a.data());
        av.push_back(nullptr);
        const pid_t pid = fork();
        if (pid < 0) return false;
        if (pid == 0)
        {
            prctl(PR_SET_PDEATHSIG, SIGTERM);
            int fd = open(log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
            if (fd >= 0) { dup2(fd, 1); dup2(fd, 2); close(fd); }
            execv(av[0], av.data());
            _exit(127);
        }
        p.pid = pid;
        p.handle = reinterpret_cast<void *>(static_cast<intptr_t>(pid));
#endif
        p.running.store(true);
        p.started_at = std::chrono::steady_clock::now();
        p.recent_restarts.push_back(p.started_at);
        return true;
    }

    void ProcessSupervisor::killOne(SupervisedProcess &p)
    {
#ifdef _WIN32
        if (p.job) { TerminateJobObject(p.job, 1); CloseHandle(p.job); p.job = nullptr; }
        else if (p.handle) { TerminateProcess(p.handle, 1); }
        if (p.handle) { CloseHandle(p.handle); p.handle = nullptr; }
#else
        if (p.pid > 0) kill(static_cast<pid_t>(p.pid), SIGTERM);
#endif
        p.running.store(false);
        p.pid = 0;
    }

    void ProcessSupervisor::reapOne(SupervisedProcess &p)
    {
#ifdef _WIN32
        if (!p.handle) return;
        DWORD code = 0;
        if (GetExitCodeProcess(p.handle, &code) && code != STILL_ACTIVE)
        {
            p.exit_code.store(static_cast<int>(code));
            p.running.store(false);
            p.last_exit_at = std::chrono::steady_clock::now();
            CloseHandle(p.handle);
            p.handle = nullptr;
            if (p.job) { CloseHandle(p.job); p.job = nullptr; }
        }
#else
        int status = 0;
        const pid_t r = waitpid(static_cast<pid_t>(p.pid), &status, WNOHANG);
        if (r == p.pid && p.pid > 0)
        {
            p.exit_code.store(WIFEXITED(status) ? WEXITSTATUS(status) : -1);
            p.running.store(false);
            p.last_exit_at = std::chrono::steady_clock::now();
            p.pid = 0;
        }
#endif
    }

    Status ProcessSupervisor::startAll()
    {
        if (!opt_.spawn)
            return Status::Ok();
        std::lock_guard<std::mutex> lk(mtx_);
        for (auto &[_, p] : procs_)
            if (p->enabled && !p->running.load())
                spawnOne(*p);
        if (!monitor_.joinable())
            monitor_ = std::thread([this] { monitorLoop(); });
        return Status::Ok();
    }

    void ProcessSupervisor::stopAll()
    {
        stop_.store(true);
        if (monitor_.joinable())
            monitor_.join();
        std::lock_guard<std::mutex> lk(mtx_);
        for (auto &[_, p] : procs_)
            killOne(*p);
    }

    void ProcessSupervisor::start(const std::string &name)
    {
        std::shared_ptr<SupervisedProcess> p;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            auto it = procs_.find(name);
            if (it == procs_.end()) return;
            p = it->second;
        }
        if (!p->running.load()) spawnOne(*p);
    }

    void ProcessSupervisor::stop(const std::string &name)
    {
        std::shared_ptr<SupervisedProcess> p;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            auto it = procs_.find(name);
            if (it == procs_.end()) return;
            p = it->second;
        }
        killOne(*p);
    }

    void ProcessSupervisor::restart(const std::string &name)
    {
        stop(name);
        start(name);
    }

    void ProcessSupervisor::monitorLoop()
    {
        while (!stop_.load())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            std::vector<std::shared_ptr<SupervisedProcess>> snapshot;
            {
                std::lock_guard<std::mutex> lk(mtx_);
                for (auto &[_, p] : procs_) snapshot.push_back(p);
            }
            const auto now = std::chrono::steady_clock::now();
            for (auto &p : snapshot)
            {
                if (p->running.load())
                    reapOne(*p);
                if (p->running.load() || !p->enabled.load())
                    continue;
                // 退出了：非 0 退出码 → 退避重启
                // 清理 30 分钟窗口外的重启记录
                auto &rr = p->recent_restarts;
                rr.erase(std::remove_if(rr.begin(), rr.end(), [&](const auto &t) { return now - t > std::chrono::minutes(30); }), rr.end());
                if (rr.size() >= 5)
                    continue; // 停止重试
                if (now - p->last_exit_at < std::chrono::seconds(p->backoff_s))
                    continue;
                if (p->exit_code.load() == 0)
                    continue; // 正常退出（手动停止）不重启
                ++p->restarts;
                spawnOne(*p);
                p->backoff_s = std::min(30, p->backoff_s * 2);
            }
        }
    }

    bool ProcessSupervisor::anyRunning() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        for (const auto &[_, p] : procs_)
            if (p->running.load())
                return true;
        return false;
    }

    nlohmann::json ProcessSupervisor::statusJson() const
    {
        nlohmann::json j = nlohmann::json::object();
        std::lock_guard<std::mutex> lk(mtx_);
        for (const auto &[name, p] : procs_)
        {
            j[name] = {{"enabled", p->enabled.load()}, {"running", p->running.load()}, {"exit_code", p->exit_code.load()},
                       {"restarts", p->restarts.load()}, {"pid", p->pid}, {"backoff_s", p->backoff_s}};
        }
        return j;
    }
} // namespace pv::server
