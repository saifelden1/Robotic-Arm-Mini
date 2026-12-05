/* Native Windows x64 launchers. Build with ARM_SETUP=1 or ARM_SETUP=0.
 * No shell command interpolation: CreateProcessW receives an explicit executable.
 * The complete project folder remains the source of scripts and calibration.
 */
#define UNICODE
#define _UNICODE
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <wchar.h>

#ifndef ARM_SETUP
#define ARM_SETUP 0
#endif
#define CAP 32768

static int stop_with_message(const wchar_t *message) {
    wchar_t line[8];
    fwprintf(stderr, L"%ls\n\nPress Enter to close.\n", message);
    fgetws(line, 8, stdin);
    return 1;
}

static int file_exists(const wchar_t *path) {
    DWORD attrs = GetFileAttributesW(path);
    return attrs != INVALID_FILE_ATTRIBUTES && !(attrs & FILE_ATTRIBUTE_DIRECTORY);
}

int wmain(void) {
    wchar_t root[CAP], executable[CAP], script[CAP], command[CAP];
    DWORD length = GetModuleFileNameW(NULL, root, CAP);
    if (!length || length >= CAP) return stop_with_message(L"Cannot locate the launcher folder.");
    wchar_t *last = wcsrchr(root, L'\\');
    if (!last) return stop_with_message(L"Cannot locate the project folder.");
    *last = L'\0';
    int n;
    if (ARM_SETUP) {
        wchar_t system[CAP];
        DWORD count = GetSystemDirectoryW(system, CAP);
        if (!count || count >= CAP) return stop_with_message(L"Cannot locate Windows PowerShell.");
        n = swprintf(executable, CAP, L"%ls\\WindowsPowerShell\\v1.0\\powershell.exe", system);
        if (n < 0 || n >= CAP) return stop_with_message(L"Project path is too long.");
        n = swprintf(script, CAP, L"%ls\\scripts\\windows\\setup.ps1", root);
        if (n < 0 || n >= CAP) return stop_with_message(L"Project path is too long.");
        if (!file_exists(script)) return stop_with_message(L"Setup script missing. Extract or clone the complete project folder.");
        n = swprintf(command, CAP, L"\"%ls\" -NoLogo -NoProfile -ExecutionPolicy Bypass -File \"%ls\"", executable, script);
    } else {
        wchar_t calibration[CAP];
        n = swprintf(executable, CAP, L"%ls\\.venv\\Scripts\\python.exe", root);
        if (n < 0 || n >= CAP) return stop_with_message(L"Project path is too long.");
        if (!file_exists(executable)) return stop_with_message(L"First run RunFirst.exe to set up Python and the GUI dependency.");
        n = swprintf(script, CAP, L"%ls\\coding\\gui\\arm_gui.py", root);
        if (n < 0 || n >= CAP) return stop_with_message(L"Project path is too long.");
        n = swprintf(calibration, CAP, L"%ls\\coding\\gui\\calibration.json", root);
        if (n < 0 || n >= CAP) return stop_with_message(L"Project path is too long.");
        if (!file_exists(script) || !file_exists(calibration)) return stop_with_message(L"GUI or calibration missing. Restore the complete project folder.");
        n = swprintf(command, CAP, L"\"%ls\" \"%ls\"", executable, script);
    }
    if (n < 0 || n >= CAP) return stop_with_message(L"Project path is too long.");
    STARTUPINFOW startup = {0};
    PROCESS_INFORMATION process = {0};
    startup.cb = sizeof(startup);
    if (!CreateProcessW(executable, command, NULL, NULL, TRUE, 0, NULL, root, &startup, &process)) {
        DWORD error = GetLastError();
        wchar_t detail[1024] = {0};
        FormatMessageW(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
                       NULL, error, 0, detail, 1024, NULL);
        fwprintf(stderr, L"Could not start the program (Windows error %lu): %ls\n", error, detail);
        return stop_with_message(L"Read the error above. Keep the project in a writable folder and rerun RunFirst if needed.");
    }
    CloseHandle(process.hThread);
    DWORD wait_result = WaitForSingleObject(process.hProcess, INFINITE);
    DWORD code = 1;
    if (wait_result != WAIT_OBJECT_0 || !GetExitCodeProcess(process.hProcess, &code)) {
        CloseHandle(process.hProcess);
        return stop_with_message(L"Could not read the program result.");
    }
    CloseHandle(process.hProcess);
    if (ARM_SETUP || code != 0) {
        wchar_t line[8];
        if (code) fwprintf(stderr, L"Program stopped with exit code %lu. Read the message above.\n", code);
        wprintf(L"\nPress Enter to close.\n");
        fgetws(line, 8, stdin);
    }
    return (int)code;
}
