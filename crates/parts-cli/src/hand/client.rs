#![forbid(unsafe_code)]

//! A single-slot mailbox keeps slow redraws from replaying obsolete input.
use super::protocol::*;
use std::io;
use std::net::UdpSocket;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
#[cfg(unix)]
use std::{
    io::{Read, Write},
    os::unix::net::UnixStream,
};

const POLL: Duration = Duration::from_millis(20);

pub fn udp_address() -> String {
    let value = std::env::var("PARTS_HAND_UDP").unwrap_or_default();
    if value.is_empty() {
        "127.0.0.1:52999".into()
    } else if let Ok(port) = value.parse::<u16>() {
        format!("127.0.0.1:{port}")
    } else {
        value
    }
}

#[derive(Default, Debug)]
pub struct HolosClientState {
    pub latest: Option<HolosStateMessage>,
    pub error: Option<String>,
}

enum Request {
    Stop,
    Recenter,
}

pub struct HolosClient {
    state: Arc<Mutex<HolosClientState>>,
    tx: mpsc::Sender<Request>,
    worker: Option<JoinHandle<()>>,
}

impl HolosClient {
    pub fn start() -> Self {
        Self::spawn(None, udp_address(), true)
    }

    pub fn with_socket(path: PathBuf) -> Self {
        Self::spawn(Some(path), udp_address(), false)
    }

    pub fn with_udp(addr: String) -> Self {
        Self::spawn(None, addr, false)
    }

    fn spawn(path: Option<PathBuf>, addr: String, discover: bool) -> Self {
        let state = Arc::new(Mutex::new(HolosClientState::default()));
        let mailbox = state.clone();
        let (tx, rx) = mpsc::channel();
        let worker = thread::spawn(move || {
            loop {
                let socket_path = if discover {
                    discover_holos_socket()
                } else {
                    path.clone()
                };
                let mut stream = match Transport::open(socket_path.as_ref(), &addr, true) {
                    Ok(stream) => stream,
                    Err(err) => {
                        mailbox.lock().unwrap().error = Some(err.to_string());
                        if matches!(
                            rx.recv_timeout(Duration::from_millis(500)),
                            Ok(Request::Stop) | Err(mpsc::RecvTimeoutError::Disconnected)
                        ) {
                            return;
                        }
                        continue;
                    }
                };
                let mut retry_at = Instant::now() + Duration::from_secs(1);
                loop {
                    match rx.try_recv() {
                        Ok(Request::Stop) | Err(mpsc::TryRecvError::Disconnected) => return,
                        Ok(Request::Recenter) => {
                            if let Err(err) = stream.command(RECENTER) {
                                mailbox.lock().unwrap().error = Some(err.to_string());
                            }
                        }
                        Err(mpsc::TryRecvError::Empty) => {}
                    }
                    match stream.read(POLL) {
                        Ok(Some(msg)) => {
                            *mailbox.lock().unwrap() = HolosClientState {
                                latest: Some(msg),
                                error: None,
                            };
                        }
                        Ok(None) => {}
                        Err(err) => {
                            *mailbox.lock().unwrap() = HolosClientState {
                                latest: None,
                                error: Some(err.to_string()),
                            };
                            // Avoid a tight reconnect loop on a closing daemon.
                            if matches!(
                                rx.recv_timeout(Duration::from_millis(200)),
                                Ok(Request::Stop) | Err(mpsc::RecvTimeoutError::Disconnected)
                            ) {
                                return;
                            }
                            break;
                        }
                    }
                    if matches!(stream, Transport::Udp(_)) && Instant::now() >= retry_at {
                        if path.is_some() || (discover && discover_holos_socket().is_some()) {
                            break;
                        }
                        retry_at = Instant::now() + Duration::from_secs(1);
                    }
                }
            }
        });
        Self {
            state,
            tx,
            worker: Some(worker),
        }
    }

    pub fn take_latest(&self) -> HolosClientState {
        std::mem::take(&mut *self.state.lock().unwrap())
    }

    pub fn recenter(&self) {
        let _ = self.tx.send(Request::Recenter);
    }
}

impl Drop for HolosClient {
    fn drop(&mut self) {
        let _ = self.tx.send(Request::Stop);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

#[cfg(unix)]
fn write_command(socket: &mut UnixStream, line: &str) -> io::Result<()> {
    socket.write_all(format!("{}\n", line.trim_end()).as_bytes())
}

#[cfg(unix)]
struct Subscription {
    socket: UnixStream,
    spatial: bool,
    partial: Vec<u8>,
}

#[cfg(unix)]
impl Drop for Subscription {
    fn drop(&mut self) {
        if self.spatial {
            let _ = write_command(&mut self.socket, OFF);
        }
    }
}

enum Transport {
    #[cfg(unix)]
    Unix(Subscription),
    Udp(UdpSocket),
}

impl Transport {
    fn open(path: Option<&PathBuf>, addr: &str, spatial: bool) -> io::Result<Self> {
        #[cfg(unix)]
        if let Some(path) = path
            && let Ok(mut socket) = UnixStream::connect(path)
        {
            socket.set_write_timeout(Some(Duration::from_millis(100)))?;
            write_command(&mut socket, SUBSCRIBE)?;
            if spatial {
                write_command(&mut socket, SPATIAL)?;
            }
            return Ok(Self::Unix(Subscription {
                socket,
                spatial,
                partial: Vec::new(),
            }));
        }
        #[cfg(not(unix))]
        let _ = (path, spatial);
        UdpSocket::bind(addr).map(Self::Udp)
    }

    fn command(&mut self, cmd: &str) -> io::Result<()> {
        #[cfg(unix)]
        if let Self::Unix(sub) = self {
            return write_command(&mut sub.socket, cmd);
        }
        #[cfg(not(unix))]
        let _ = cmd;
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "Holos commands require a Unix socket",
        ))
    }

    fn read(&mut self, timeout: Duration) -> io::Result<Option<HolosStateMessage>> {
        let mut buf = [0u8; 65536];
        let result = match self {
            #[cfg(unix)]
            Self::Unix(sub) => {
                sub.socket.set_read_timeout(Some(timeout))?;
                sub.socket.read(&mut buf)
            }
            Self::Udp(socket) => {
                socket.set_read_timeout(Some(timeout))?;
                socket.recv(&mut buf)
            }
        };
        let n = match result {
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                return Ok(None);
            }
            result => result?,
        };
        #[cfg(unix)]
        if let Self::Unix(sub) = self {
            if n == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "Holos disconnected",
                ));
            }
            sub.partial.extend_from_slice(&buf[..n]);
            if sub.partial.len() > 256 * 1024 {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "oversize Holos line",
                ));
            }
            let Some(end) = sub.partial.iter().rposition(|&b| b == b'\n') else {
                return Ok(None);
            };
            let msg = last_state(&sub.partial[..end]);
            sub.partial.drain(..=end);
            return Ok(msg);
        }
        Ok(last_state(&buf[..n]))
    }
}

fn last_state(data: &[u8]) -> Option<HolosStateMessage> {
    data.rsplit(|&b| b == b'\n')
        .filter(|line| !line.is_empty())
        .find_map(decode_state)
}

/// Read-only probes never change the daemon's camera mode.
pub fn probe_holos_once(timeout_ms: u64) -> io::Result<HolosStateMessage> {
    let mut stream = Transport::open(discover_holos_socket().as_ref(), &udp_address(), false)?;
    let start = Instant::now();
    let timeout = Duration::from_millis(timeout_ms);
    loop {
        let remaining = timeout.saturating_sub(start.elapsed());
        if remaining.is_zero() {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "No Holos state received",
            ));
        }
        if let Some(msg) = stream.read(remaining)? {
            return Ok(msg);
        }
    }
}

pub fn send_holos_command(cmd_json: &str) -> io::Result<()> {
    #[cfg(unix)]
    if let Some(path) = discover_holos_socket() {
        let mut socket = UnixStream::connect(path)?;
        socket.set_write_timeout(Some(Duration::from_millis(100)))?;
        return write_command(&mut socket, cmd_json);
    }
    #[cfg(not(unix))]
    let _ = cmd_json;
    Err(io::Error::new(
        io::ErrorKind::NotFound,
        "holos.sock unavailable",
    ))
}
