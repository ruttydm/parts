#![forbid(unsafe_code)]

fn main() {
    let code = parts_cli::cli::run_cli();
    if code != 0 {
        std::process::exit(code);
    }
}
