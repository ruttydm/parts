#![forbid(unsafe_code)]

fn main() {
    let code = parts_cli::cli::run_from_args(std::env::args());
    if code != 0 {
        std::process::exit(code);
    }
}
