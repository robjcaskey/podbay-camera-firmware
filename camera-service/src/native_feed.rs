//! Bounded native gray16 snapshots/feeds. No sensor reconfiguration or JPEG.
#[derive(Debug, PartialEq, Eq)]
pub struct Request {
    pub sequence: u64,
    pub width: u32,
    pub height: u32,
    pub frames: u32,
    pub interval_ms: u64,
}
impl Request {
    pub fn parse(command: &str, source_width: u32, source_height: u32) -> Result<Self, String> {
        let f: Vec<_> = command.split_whitespace().collect();
        let (sequence,width,height,frames,interval_ms)=match f.as_slice(){
            ["SNAPSHOT",s,w,h]=>(*s,*w,*h,"1","0"),
            ["FEED",s,w,h,n,ms]=>(*s,*w,*h,*n,*ms),
            _=>return Err("expected SNAPSHOT sequence width height or FEED sequence width height frames interval_ms".into()),
        };
        let request = Self {
            sequence: sequence.parse().map_err(|_| "invalid sequence")?,
            width: width.parse().map_err(|_| "invalid width")?,
            height: height.parse().map_err(|_| "invalid height")?,
            frames: frames.parse().map_err(|_| "invalid frame count")?,
            interval_ms: interval_ms.parse().map_err(|_| "invalid interval")?,
        };
        if request.width == 0
            || request.height == 0
            || request.width > source_width
            || request.height > source_height
            || u64::from(request.width) * u64::from(request.height) > 640 * 480
        {
            return Err("native snapshot must fit source and contain at most 307200 pixels".into());
        }
        if !(1..=60).contains(&request.frames)
            || (f[0] == "FEED" && !(200..=2000).contains(&request.interval_ms))
            || request
                .sequence
                .checked_add(u64::from(request.frames) - 1)
                .is_none()
        {
            return Err(
                "feed requires 1..60 frames, 200..2000 ms interval and non-overflowing sequence"
                    .into(),
            );
        }
        Ok(request)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn validates_before_allocating_or_acquiring() {
        assert_eq!(
            Request::parse("SNAPSHOT 4 500 375", 2000, 1500)
                .unwrap()
                .frames,
            1
        );
        assert!(Request::parse("SNAPSHOT 4 0 375", 2000, 1500).is_err());
        assert!(Request::parse("SNAPSHOT 4 640 480", 128, 96).is_err());
        assert!(Request::parse("SNAPSHOT 4 2000 1500", 2000, 1500).is_err());
        assert!(Request::parse("FEED 18446744073709551615 64 48 2 1000", 2000, 1500).is_err());
        assert!(Request::parse("FEED 0 500 375 61 1000", 2000, 1500).is_err());
        assert!(Request::parse("FEED 0 500 375 10 0", 2000, 1500).is_err());
        assert!(Request::parse("FEED 0 500 375 10 1000", 2000, 1500).is_ok());
    }
}
