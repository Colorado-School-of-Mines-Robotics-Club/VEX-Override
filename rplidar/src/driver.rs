use bitter::LittleEndianReader;
use defmt::{Format, warn};
use embedded_io_async::{ErrorType, Read, Write};

use crate::protocol::{ParsingState, Response, ResponseDescriptor, ResponseType};
pub struct RPLidarDriver<R, W>
where
	R: Read,
	W: Write,
	<R as ErrorType>::Error: Format,
{
	reader: R,
	writier: W,
}

impl<R, W> RPLidarDriver<R, W>
where
	R: Read,
	W: Write,
	<R as ErrorType>::Error: Format,
{
	/// Will read a response descriptor from the LIDAR.
	///
	/// This function will discard data until a response descriptor tag is seen, to ensure alignment.
	pub async fn read_response_descriptor(
		&mut self,
		kind: ResponseType,
		buf: &mut [u8],
	) -> ResponseDescriptor {
		let mut wanted_bytes = 1;
		let mut read = 0;
		loop {
			// Attempt to read one byte
			if let Err(e) = self
				.reader
				.read_exact(&mut buf[read..(read + wanted_bytes)])
				.await
			{
				warn!(
					"UART error while waiting for LIDAR response descriptor: {}",
					e
				);
				continue;
			};
			read += wanted_bytes;

			// Try to parse our current run
			match ResponseDescriptor::parse(&mut LittleEndianReader::new(&buf[..read])) {
				// If it parses successfully and is the one we want, just return it
				ParsingState::Done(rd) if rd.response_type == kind => {
					break rd;
				}
				// If it looks legit but unfinished, just keep reading bytes
				ParsingState::Unfinished(rest) => {
					wanted_bytes = rest;
					continue;
				}
				// If it doesn't look legit, or is an incorrect type reset the read count (ignore the data) and keep trying
				_ => {
					read = 0;
					wanted_bytes = 1;
					continue;
				}
			}
		}
	}
}
