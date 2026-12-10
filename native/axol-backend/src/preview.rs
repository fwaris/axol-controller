use serde_json::{Value, json};
use std::{io::Read, time::Instant};
use tiny_http::{Header, Method, Request, Response, Server};
use uuid::Uuid;

#[derive(Default)]
struct Playback {
    plan: Value,
    review: Option<(Uuid, Instant, bool)>,
}

impl Playback {
    fn load(&mut self, plan: Value) -> Result<Value, &'static str> {
        let vector = |row: &Value, width| {
            row.as_array().is_some_and(|a| {
                a.len() == width && a.iter().all(|v| v.as_f64().is_some_and(f64::is_finite))
            })
        };
        let native = plan["path16"]
            .as_array()
            .is_some_and(|a| a.len() == 61 && a.iter().all(|row| vector(row, 16)));
        let links = plan["links"].as_array().is_some_and(|a| {
            a.len() == 61
                && a.iter().all(|frame| {
                    frame
                        .as_array()
                        .is_some_and(|f| f.len() == 18 && f.iter().all(|p| vector(p, 3)))
                })
        });
        let table = &plan["workspace"];
        if !native
            || !links
            || plan["duration"].as_f64() != Some(0.5)
            || plan["rate"].as_f64() != Some(120.0)
            || plan["id"]
                .as_str()
                .and_then(|s| Uuid::parse_str(s).ok())
                .is_none()
            || !plan["digest"]
                .as_str()
                .is_some_and(|s| s.len() == 64 && s.bytes().all(|b| b.is_ascii_hexdigit()))
            || !table.as_object().is_some_and(|t| t.len() == 5)
            || !["height", "near", "far", "right", "left"]
                .iter()
                .all(|k| table[*k].as_f64().is_some_and(f64::is_finite))
        {
            return Err("Invalid preview segment");
        }
        self.plan = plan;
        self.review = None;
        Ok(json!({"ok":true}))
    }
    fn status(&self) -> Value {
        json!({"id":self.plan["id"],"digest":self.plan["digest"],"completed":self.review.is_some_and(|(_,_,done)|done)})
    }
    fn post(&mut self, path: &str, v: Value, now: Instant) -> Result<Value, &'static str> {
        if path == "/plan" {
            return self.load(v);
        }
        if self.plan.is_null() || v["id"] != self.plan["id"] || v["digest"] != self.plan["digest"] {
            return Err("Preview changed");
        }
        match path {
            "/begin" => {
                let nonce = Uuid::new_v4();
                self.review = Some((nonce, now, false));
                Ok(json!({"nonce":nonce.to_string()}))
            }
            "/complete" => {
                let (nonce, start, done) = self.review.as_mut().ok_or("Playback has not begun")?;
                if v["nonce"].as_str().and_then(|s| Uuid::parse_str(s).ok()) != Some(*nonce)
                    || now.duration_since(*start).as_secs_f64() < 0.5
                {
                    return Err("Entire current segment must play first");
                }
                *done = true;
                Ok(self.status())
            }
            _ => Err("Unknown request"),
        }
    }
}
fn reply(req: Request, code: u16, kind: &str, body: String) {
    let response = Response::from_string(body)
        .with_status_code(code)
        .with_header(Header::from_bytes("Content-Type", kind).unwrap())
        .with_header(Header::from_bytes("Cache-Control", "no-store").unwrap());
    let _ = req.respond(response);
}
pub fn serve(token: &str) -> super::Result<()> {
    if token.len() != 32 || !token.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err("Invalid preview token".into());
    }
    let server = Server::http("127.0.0.1:0").map_err(|e| e.to_string())?;
    println!(
        "POLICY_PREVIEW_READY {}",
        server.server_addr().to_ip().unwrap().port()
    );
    let mut state = Playback::default();
    for mut req in server.incoming_requests() {
        let path = req.url().to_owned();
        if req.method() == &Method::Get && path == "/" {
            reply(
                req,
                200,
                "text/html; charset=utf-8",
                include_str!("../../../policy/preview.html").to_owned(),
            );
            continue;
        }
        if !req
            .headers()
            .iter()
            .any(|h| h.field.equiv("Authorization") && h.value.as_str() == token)
        {
            reply(
                req,
                403,
                "application/json",
                json!({"error":"Unauthorized"}).to_string(),
            );
            continue;
        }
        let result = match (req.method(), path.as_str()) {
            (&Method::Get, "/status") => Ok(state.status()),
            (&Method::Get, "/plan") => Ok(state.plan.clone()),
            (&Method::Post, "/plan" | "/begin" | "/complete") => {
                let mut bytes = Vec::new();
                if req
                    .as_reader()
                    .take(1 << 20)
                    .read_to_end(&mut bytes)
                    .is_err()
                    || bytes.len() >= (1 << 20)
                {
                    Err("Invalid preview payload")
                } else {
                    serde_json::from_slice(&bytes)
                        .map_err(|_| "Invalid JSON")
                        .and_then(|v| state.post(&path, v, Instant::now()))
                }
            }
            _ => {
                reply(req, 404, "application/json", "{}".into());
                continue;
            }
        };
        match result {
            Ok(v) => reply(req, 200, "application/json", v.to_string()),
            Err(e) => reply(req, 400, "application/json", json!({"error":e}).to_string()),
        }
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn completion_requires_current_identity_nonce_and_elapsed_segment() {
        let mut playback = Playback::default();
        let mut plan = json!({
            "id":Uuid::new_v4().to_string(),"digest":"a".repeat(64),"duration":0.5,"rate":120,
            "path16":vec![[0.;16];61],"links":vec![[[0.;3];18];61],
            "workspace":{"height":0.57,"near":0.1,"far":0.5,"left":0.3,"right":-0.3}
        });
        let start = Instant::now();
        playback.load(plan.clone()).unwrap();
        let mut identity = json!({"id":plan["id"],"digest":plan["digest"]});
        identity["nonce"] =
            playback.post("/begin", identity.clone(), start).unwrap()["nonce"].clone();
        assert!(playback.post("/complete", identity.clone(), start).is_err());
        let end = start + Duration::from_millis(500);
        assert_eq!(
            playback.post("/complete", identity.clone(), end).unwrap()["completed"],
            true
        );
        plan["id"] = json!(Uuid::new_v4().to_string());
        playback.load(plan).unwrap();
        assert_eq!(playback.status()["completed"], false);
        assert!(playback.post("/complete", identity, end).is_err());
    }
}
