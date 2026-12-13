//! The desktop app: the UI in the system's webview (WebView2, WKWebView or WebKitGTK), the kernel natively in the
//! app's process.
//!
//! The page talks to the kernel through commands of the webview's IPC, as the UI talks to the debug server over HTTP:
//! [`kernel_exchange`] hands the request of an exchange (raw bytes, with the session's ID and the exchange's number as
//! headers) to the sessions this process hosts and answers with the envelope of the reply; [`kernel_stop`] stops the
//! exchanges of a session up to a number. The sessions run on threads of their own, never on the thread of the
//! window, and the kernel's parallel work on its pool. A bug of a feature leaves its reproduction file in the
//! directory `bugs` of the app's data directory.
//!
//! What a browser does with a download and a new tab, the app does with the system's dialog to save a file
//! ([`save_file`]) and the system's browser ([`open_page`]).

use std::path::PathBuf;
use std::sync::Arc;

use percent_encoding::percent_decode_str;
use pm_api::host::{DirectorySink, EXCHANGE_HEADER, SESSION_HEADER, Sessions, log};
use tauri::http::HeaderMap;
use tauri::ipc::{InvokeBody, Request, Response};
use tauri::{AppHandle, Manager, State, Url};
use tauri_plugin_dialog::DialogExt;
use tauri_plugin_opener::OpenerExt;

/// The header of [`save_file`] with the name the file is offered under, percent-encoded (headers are ASCII).
pub const FILE_NAME_HEADER: &str = "X-File-Name";

/// The directory of the reproduction files of bugs, in the app's data directory.
const BUG_DIRECTORY: &str = "bugs";

/// The schemes of the addresses [`open_page`] opens: pages of the web, never files or programs of the machine.
const WEB_SCHEMES: [&str; 2] = ["http", "https"];

/// The exit status when the app cannot start: its webview, its window or its data directory are unusable.
const STATUS_START_FAILED: i32 = 1;

/// The kernel of the app: the sessions of its pages.
struct Kernel {
    sessions: Arc<Sessions>,
}

/// Runs the app until its last window closes, and returns the exit status of the process.
///
/// # Errors
/// Returns [`STATUS_START_FAILED`] after logging why, if the app cannot start.
pub fn run() -> i32 {
    let started = tauri::Builder::default()
        .plugin(tauri_plugin_dialog::init())
        .plugin(tauri_plugin_opener::init())
        .setup(|app| {
            let bugs = app.path().app_data_dir()?.join(BUG_DIRECTORY);
            let sink = DirectorySink::new(&bugs)?;
            log(format_args!(
                "purrametric {}, kernel {}, reproduction files in {}",
                app.package_info().version,
                pm_api::KERNEL_VERSION,
                bugs.display()
            ));
            app.manage(Kernel {
                sessions: Arc::new(Sessions::new(Arc::new(sink))),
            });
            Ok(())
        })
        .invoke_handler(tauri::generate_handler![
            kernel_exchange,
            kernel_stop,
            save_file,
            open_page
        ])
        .run(tauri::generate_context!());
    match started {
        Ok(()) => 0,
        Err(error) => {
            log(format_args!("cannot start: {error}"));
            STATUS_START_FAILED
        }
    }
}

/// Handles the request of one exchange: the raw body is the JSON of the request, the headers name the session
/// ([`SESSION_HEADER`]) and the number of the exchange ([`EXCHANGE_HEADER`]). Resolves with the envelope of the reply
/// as raw bytes. Runs on a thread of its own, so that the window stays responsive and a stop reaches the session.
///
/// # Errors
/// A text for the developer, which the page's transport takes as an unreachable kernel: the body is no raw bytes, a
/// header is missing or no number, or the request panicked past the guard of every request (the session is then
/// dropped, see [`Sessions::handle`]).
#[tauri::command]
async fn kernel_exchange(
    kernel: State<'_, Kernel>,
    request: Request<'_>,
) -> Result<Response, String> {
    let body = raw_body(request.body())?;
    let session = header(request.headers(), SESSION_HEADER)?.to_string();
    let exchange = exchange_number(header(request.headers(), EXCHANGE_HEADER)?)?;
    let sessions = kernel.sessions.clone();
    let reply =
        tauri::async_runtime::spawn_blocking(move || sessions.handle(&session, exchange, &body))
            .await
            .map_err(|error| format!("the request panicked: {error}"))?;
    Ok(Response::new(reply))
}

/// Stops the exchanges of the session `session` up to `exchange`; see [`Sessions::stop`]. Never waits for a running
/// request.
#[tauri::command]
fn kernel_stop(kernel: State<'_, Kernel>, session: String, exchange: u64) {
    kernel.sessions.stop(&session, exchange);
}

/// Lets the user save the raw body as a file in the system's dialog, offered under the name in [`FILE_NAME_HEADER`]
/// and filtered by its extension. Resolves whether it was saved: false if the user cancelled.
///
/// # Errors
/// A text for the developer, which the page takes as a file that could not be written: the body is no raw bytes, the
/// header is missing or no name, the dialog gave no path, or the file system refused the file.
#[tauri::command]
async fn save_file(app: AppHandle, request: Request<'_>) -> Result<bool, String> {
    let bytes = raw_body(request.body())?;
    let name = file_name(header(request.headers(), FILE_NAME_HEADER)?)?;
    let mut dialog = app.dialog().file().set_file_name(&name);
    if let Some(extension) = extension(&name) {
        dialog = dialog.add_filter(extension.clone(), &[extension.as_str()]);
    }
    // The dialog waits for the user; it must not block the thread of the window, which shows it.
    let chosen = tauri::async_runtime::spawn_blocking(move || dialog.blocking_save_file())
        .await
        .map_err(|error| format!("the dialog panicked: {error}"))?;
    let Some(chosen) = chosen else {
        return Ok(false);
    };
    let path: PathBuf = chosen
        .into_path()
        .map_err(|error| format!("no path of a file: {error}"))?;
    std::fs::write(&path, bytes)
        .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
    Ok(true)
}

/// Opens the address `url` in the system's browser.
///
/// # Errors
/// A text for the developer: the address is no page of the web (see [`web_address`]), or the system cannot open it.
#[tauri::command]
fn open_page(app: AppHandle, url: String) -> Result<(), String> {
    let url = web_address(&url)?;
    app.opener()
        .open_url(url.as_str(), None::<&str>)
        .map_err(|error| format!("cannot open {url}: {error}"))
}

/// The raw bytes of the body of a request.
///
/// # Errors
/// A text for the developer if the body is JSON instead.
fn raw_body(body: &InvokeBody) -> Result<Vec<u8>, String> {
    match body {
        InvokeBody::Raw(bytes) => Ok(bytes.clone()),
        InvokeBody::Json(_) => Err("the body is JSON, not raw bytes".to_string()),
    }
}

/// The value of the header `name`.
///
/// # Errors
/// A text for the developer if the header is missing or not ASCII.
fn header<'a>(headers: &'a HeaderMap, name: &str) -> Result<&'a str, String> {
    headers
        .get(name)
        .ok_or_else(|| format!("no header {name}"))?
        .to_str()
        .map_err(|_| format!("the header {name} is not ASCII"))
}

/// The number of an exchange, as its header carries it.
///
/// # Errors
/// A text for the developer if `value` is no number of an exchange.
fn exchange_number(value: &str) -> Result<u64, String> {
    value
        .parse()
        .map_err(|_| format!("the exchange {value} is no number"))
}

/// The name of a file as the page sent it, percent-encoded.
///
/// # Errors
/// A text for the developer if the decoded name is no UTF-8, is empty, or names a directory (contains a separator of
/// paths): the dialog offers a name in the directory the user chooses, never a path.
fn file_name(encoded: &str) -> Result<String, String> {
    let name = percent_decode_str(encoded)
        .decode_utf8()
        .map_err(|_| format!("the name {encoded} is not UTF-8"))?;
    if name.is_empty() || name.contains(['/', '\\']) {
        return Err(format!("{name:?} is no name of a file"));
    }
    Ok(name.into_owned())
}

/// The extension of the file name `name`, without its dot, if it has one: the text after its last dot, unless the name
/// begins with that dot (a hidden file of Unix) or ends with it.
fn extension(name: &str) -> Option<String> {
    let (stem, extension) = name.rsplit_once('.')?;
    (!stem.is_empty() && !extension.is_empty()).then(|| extension.to_string())
}

/// `url` as an address of a page of the web.
///
/// # Errors
/// A text for the developer if `url` is no absolute address, or its scheme is none of [`WEB_SCHEMES`].
fn web_address(url: &str) -> Result<Url, String> {
    let parsed = Url::parse(url).map_err(|error| format!("{url} is no address: {error}"))?;
    if !WEB_SCHEMES.contains(&parsed.scheme()) {
        return Err(format!("{url} is no page of the web"));
    }
    Ok(parsed)
}

#[cfg(test)]
mod tests {
    use tauri::http::HeaderValue;

    use super::*;

    #[test]
    fn a_raw_body_is_its_bytes_and_json_is_refused() {
        assert_eq!(raw_body(&InvokeBody::Raw(vec![1, 2])), Ok(vec![1, 2]));
        assert!(raw_body(&InvokeBody::Json(serde_json::json!({}))).is_err());
    }

    #[test]
    fn a_header_is_found_by_its_name_in_any_case_and_a_missing_one_is_an_error() {
        let mut headers = HeaderMap::new();
        headers.insert("x-session", HeaderValue::from_static("s1"));
        assert_eq!(header(&headers, SESSION_HEADER), Ok("s1"));
        assert!(header(&headers, EXCHANGE_HEADER).is_err());
    }

    #[test]
    fn the_number_of_an_exchange_is_a_number() {
        assert_eq!(exchange_number("17"), Ok(17));
        assert!(exchange_number("").is_err());
        assert!(exchange_number("-1").is_err());
    }

    #[test]
    fn a_file_name_is_decoded_and_never_a_path() {
        assert_eq!(
            file_name("Gr%C3%B6%C3%9Fe%201.step"),
            Ok("Größe 1.step".to_string())
        );
        assert!(file_name("").is_err());
        assert!(file_name("..%2Fsecret").is_err());
        assert!(file_name("a%5Cb.txt").is_err());
        assert!(file_name("%FF").is_err());
    }

    #[test]
    fn the_extension_is_after_the_last_dot_of_a_name_that_does_not_begin_or_end_with_it() {
        assert_eq!(extension("part.v2.step"), Some("step".to_string()));
        assert_eq!(extension("cage.obj"), Some("obj".to_string()));
        assert_eq!(extension("README"), None);
        assert_eq!(extension(".profile"), None);
        assert_eq!(extension("part."), None);
    }

    #[test]
    fn only_pages_of_the_web_are_opened() {
        assert!(web_address("https://example.org/a").is_ok());
        assert!(web_address("http://localhost:5174/docs/").is_ok());
        assert!(web_address("file:///etc/passwd").is_err());
        assert!(web_address("/docs/").is_err());
        assert!(web_address("javascript:alert(1)").is_err());
    }
}
