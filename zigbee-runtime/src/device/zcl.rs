//! Application ZCL: local cluster lookup, Identify, dispatch of incoming
//! application frames, outgoing ZCL frames and attribute reports.

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Whether the Identify cluster is active on the given endpoint.
    pub fn is_identifying(&self, endpoint: u8) -> bool {
        self.identify_clusters
            .iter()
            .find(|entry| entry.endpoint == endpoint)
            .is_some_and(|entry| entry.cluster.is_identifying())
    }

    /// Consume a pending Identify trigger effect for an endpoint.
    pub fn take_identify_effect(&mut self, endpoint: u8) -> Option<(u8, u8)> {
        self.identify_clusters
            .iter_mut()
            .find(|entry| entry.endpoint == endpoint)
            .and_then(|entry| entry.cluster.take_pending_effect())
    }

    pub(crate) fn tick_identify_clusters(&mut self, elapsed_secs: u16) {
        for entry in &mut self.identify_clusters {
            entry.cluster.tick(elapsed_secs);
        }
    }

    pub(crate) fn reset_identify_clusters(&mut self) {
        for entry in &mut self.identify_clusters {
            entry.cluster = IdentifyCluster::new();
        }
    }

    #[cfg(test)]
    fn endpoint_has_server_cluster(&self, endpoint: u8, cluster_id: ClusterId) -> bool {
        self.endpoints.iter().any(|configured| {
            configured.endpoint == endpoint && configured.server_clusters.contains(&cluster_id)
        })
    }

    // Immutable cluster lookup. The receive path's read-only ZCL dispatch now
    // lives in the `MacDriver`-independent `zcl_dispatch::LocalZclCtx`, so this
    // is only exercised by the cluster-routing unit tests below.
    #[cfg(test)]
    pub(crate) fn with_cluster<T>(
        &self,
        endpoint: u8,
        cluster_id: ClusterId,
        clusters: &[ClusterRef<'_>],
        access: impl FnOnce(&dyn Cluster) -> T,
    ) -> Option<T> {
        if !self.endpoint_has_server_cluster(endpoint, cluster_id) {
            return None;
        }
        match cluster_id {
            ClusterId::BASIC => Some(access(&self.basic_cluster)),
            ClusterId::IDENTIFY => self
                .identify_clusters
                .iter()
                .find(|entry| entry.endpoint == endpoint)
                .map(|entry| access(&entry.cluster)),
            _ => clusters
                .iter()
                .find(|cluster| {
                    cluster.endpoint == endpoint && cluster.cluster.cluster_id() == cluster_id
                })
                .map(|cluster| access(&*cluster.cluster)),
        }
    }

    #[cfg(test)]
    pub(crate) fn with_cluster_mut<T>(
        &mut self,
        endpoint: u8,
        cluster_id: ClusterId,
        clusters: &mut [ClusterRef<'_>],
        access: impl FnOnce(&mut dyn Cluster) -> T,
    ) -> Option<T> {
        if !self.endpoint_has_server_cluster(endpoint, cluster_id) {
            return None;
        }
        match cluster_id {
            ClusterId::BASIC => Some(access(&mut self.basic_cluster)),
            ClusterId::IDENTIFY => self
                .identify_clusters
                .iter_mut()
                .find(|entry| entry.endpoint == endpoint)
                .map(|entry| access(&mut entry.cluster)),
            _ => clusters
                .iter_mut()
                .find(|cluster| {
                    cluster.endpoint == endpoint && cluster.cluster.cluster_id() == cluster_id
                })
                .map(|cluster| access(&mut *cluster.cluster)),
        }
    }

    /// The IEEE address of `src` from the NWK neighbor table/address map,
    /// or the Trust Center address for the coordinator (`0x0000`) of a
    /// centralized-security network.
    pub(crate) fn source_ieee(&self, src: ShortAddress) -> Option<u64> {
        let ieee = self.bdb.zdo().nwk().find_ieee_by_short(src).or_else(|| {
            let tc = self.bdb.zdo().aps().aib().aps_trust_center_address;
            (src.0 == 0x0000 && tc != [0; 8] && tc != [0xFF; 8]).then_some(tc)
        })?;
        Some(u64::from_le_bytes(ieee))
    }

    /// Deliver one application APS indication to the local ZCL dispatcher.
    ///
    /// Synchronous and `#[inline(never)]` so the fan-out loop and its locals
    /// never become part of the async receive future's layout.
    ///
    /// Delivery follows R22 §2.2.4.1.1: a group-addressed frame goes to every
    /// local endpoint that is a member of the group in the APS group table;
    /// the broadcast endpoint 0xFF goes to every application endpoint; other
    /// frames go to the addressed endpoint. Group and NWK-broadcast frames are
    /// dispatched as non-unicast, so they never elicit a Default Response or a
    /// Groups cluster response. When several endpoints produce an event, the
    /// first is returned (the receive API carries a single event); every
    /// endpoint's cluster state and group-table side effects are applied.
    #[inline(never)]
    pub(crate) fn dispatch_application_zcl(
        &mut self,
        clusters: &mut [ClusterRef<'_>],
        aps_indication: &zigbee_aps::apsde::ApsdeDataIndication<'_>,
        dst_ep: u8,
        cluster_id: u16,
        src_addr: u16,
        nwk_dst: ShortAddress,
    ) -> Option<event_loop::StackEvent> {
        let group = match (aps_indication.dst_addr_mode, aps_indication.dst_address) {
            (zigbee_aps::ApsAddressMode::Group, ApsAddress::Group(group)) => Some(group),
            _ => None,
        };
        let unicast = group.is_none() && nwk_dst.0 < 0xFFF8;
        let aps = self.bdb.zdo().aps();
        let targets = zcl_dispatch::delivery_endpoints(
            &self.endpoints,
            dst_ep,
            group.map(|group| aps.group_member_endpoints(group)),
        );
        if targets.is_empty() {
            rt_trace!("[RT] zcl_rx no member endpoint for dst_ep={}", dst_ep);
        }
        // Only IAS Zone needs the sender's identity (Zone Enroll Response).
        let src_ieee = if cluster_id == zigbee_zcl::ClusterId::IAS_ZONE.0 {
            self.source_ieee(ShortAddress(src_addr))
        } else {
            None
        };
        let mut event = None;
        for target in targets {
            let zcl_scratch = unsafe { &mut *self.scratch.zcl.get() };
            let ctx = zcl_dispatch::LocalZclCtx::new(
                &self.endpoints,
                &mut self.basic_cluster,
                &mut self.identify_clusters,
                &mut self.reporting,
                &mut self.remote_reporting,
                &mut self.pending_responses,
                clusters,
                zcl_scratch,
            )
            .with_unicast(unicast)
            .with_source_ieee(src_ieee);
            #[cfg(any(feature = "groups", test))]
            let ctx = ctx.with_group_table(self.bdb.zdo().aps().group_table());
            let outcome = ctx.dispatch(
                target,
                aps_indication.src_endpoint,
                cluster_id,
                src_addr,
                aps_indication.payload,
            );

            #[cfg(any(feature = "groups", test))]
            if let Some(action) = outcome.group_action {
                let aps = self.bdb.zdo_mut().aps_mut();
                match action {
                    zcl_dispatch::GroupTableAction::Add { group, endpoint } => {
                        let _ = aps.apsme_add_group(&zigbee_aps::apsme::ApsmeAddGroupRequest {
                            group_address: group,
                            endpoint,
                        });
                    }
                    zcl_dispatch::GroupTableAction::Remove { group, endpoint } => {
                        let _ =
                            aps.apsme_remove_group(&zigbee_aps::apsme::ApsmeRemoveGroupRequest {
                                group_address: group,
                                endpoint,
                            });
                    }
                    zcl_dispatch::GroupTableAction::RemoveAll { endpoint } => {
                        let _ = aps.apsme_remove_all_groups(
                            &zigbee_aps::apsme::ApsmeRemoveAllGroupsRequest { endpoint },
                        );
                    }
                }
            }

            #[cfg(feature = "finding-binding")]
            if let Some((addr, ep)) = outcome.fb_identify_target {
                let _ = self.bdb.fb_identify_responses.push((addr, ep));
            }

            if event.is_none() {
                event = outcome.event;
            }
        }
        event
    }

    /// Send a raw ZCL frame via APS→NWK→MAC.
    ///
    /// A frame larger than one APS payload is sent with APS fragmentation on
    /// router builds: `Ok` then means the first window was handed to NWK, and
    /// the delivery result is reported by
    /// [`take_fragmented_send_confirm`](Self::take_fragmented_send_confirm).
    /// Other builds refuse it with `SendError::Aps(AsduTooLong)`.
    pub async fn send_zcl_frame(
        &mut self,
        dst_addr: ShortAddress,
        dst_endpoint: u8,
        src_endpoint: u8,
        cluster_id: u16,
        zcl_data: &[u8],
    ) -> Result<(), event_loop::SendError> {
        if !self.is_joined() {
            return Err(event_loop::SendError::NotJoined);
        }

        // R22 §2.2.8.4.5: a frame larger than one APS payload is sent
        // fragmented, which requires APS acknowledgement. Only router builds
        // carry APS fragmentation; elsewhere APS refuses it with
        // ASDU_TOO_LONG.
        let fragmented =
            cfg!(feature = "router") && zcl_data.len() > zigbee_aps::apsde::APS_MAX_PAYLOAD;
        let req = zigbee_aps::apsde::ApsdeDataRequest {
            dst_addr_mode: zigbee_aps::ApsAddressMode::Short,
            dst_address: ApsAddress::Short(dst_addr),
            dst_endpoint,
            profile_id: 0x0104, // Home Automation
            cluster_id,
            src_endpoint,
            payload: zcl_data,
            tx_options: zigbee_aps::ApsTxOptions {
                use_nwk_key: true,
                ack_request: fragmented,
                fragmentation_permitted: fragmented,
                ..zigbee_aps::ApsTxOptions::default()
            },
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        };

        match self.bdb.zdo_mut().aps_mut().apsde_data_request(&req).await {
            Ok(_) => Ok(()),
            Err(e) => {
                log::warn!("[Runtime] ZCL frame send failed: {:?}", e);
                Err(event_loop::SendError::Aps(e))
            }
        }
    }

    /// Check if any attribute reports are due for a cluster and send them.
    ///
    /// Call this after updating cluster attributes (e.g., after reading sensors).
    /// The reporting engine checks configured min/max intervals and value changes,
    /// then sends a ZCL Report Attributes (0x0A) frame if needed.
    ///
    /// Due records are split across as many whole-record Report Attributes
    /// frames as needed. Records that could not be handed to APS stay pending
    /// and are reported again once their minimum interval has elapsed.
    ///
    /// Returns `true` if at least one report frame was sent.
    ///
    /// # Example
    /// ```rust,no_run,ignore
    /// temp_cluster.set_temperature(2350);
    /// let sent = device.check_and_send_cluster_reports(
    ///     1,          // endpoint
    ///     0x0402,     // Temperature Measurement cluster
    ///     temp_cluster.attributes(),
    /// ).await;
    /// ```
    pub async fn check_and_send_cluster_reports(
        &mut self,
        endpoint: u8,
        cluster_id: u16,
        store: &dyn zigbee_zcl::clusters::AttributeStoreAccess,
    ) -> bool {
        use zigbee_zcl::foundation::reporting::{AttributeReport, MAX_REPORT_CONFIGS};

        // Collecting a report marks it as reported in the engine, so never
        // collect while the send is certain to fail.
        if !self.is_joined() {
            return false;
        }

        let mut reports: heapless::Vec<AttributeReport, MAX_REPORT_CONFIGS> = heapless::Vec::new();
        self.reporting
            .check_and_collect_dyn(endpoint, cluster_id, store, &mut reports);

        if reports.is_empty() {
            return false;
        }

        let outcome = self
            .send_report_records(endpoint, cluster_id, &reports)
            .await;
        if let Some((first_unsent, _)) = outcome.failure {
            self.rearm_unsent_reports(endpoint, cluster_id, &reports[first_unsent..]);
        }
        outcome.frames_sent > 0
    }

    /// Keep reports that were collected but never handed to APS pending.
    ///
    /// The reporting engine marks a record as reported while collecting it.
    /// Re-applying the unchanged configuration clears its last reported value,
    /// so the record becomes due again once its minimum interval has elapsed
    /// instead of being silently lost until the next value change or maximum
    /// interval.
    #[inline(never)]
    fn rearm_unsent_reports(
        &mut self,
        endpoint: u8,
        cluster_id: u16,
        unsent: &[zigbee_zcl::foundation::reporting::AttributeReport],
    ) {
        use zigbee_zcl::foundation::reporting::ReportDirection;
        for record in unsent {
            let Some(config) = self
                .reporting
                .get_config(endpoint, cluster_id, ReportDirection::Send, record.id)
                .cloned()
            else {
                continue;
            };
            let _ = self
                .reporting
                .configure_for_cluster(endpoint, cluster_id, config);
        }
    }

    // ── ZCL global command response helpers ──────────────────

    /// Queue a ZCL global command response for sending in the next tick.
    ///
    /// Used by applications to respond to Read Attributes (0x00→0x01),
    /// Write Attributes (0x02→0x04), and Discover Attributes (0x0C→0x0D).
    #[allow(clippy::too_many_arguments)]
    pub fn queue_global_response(
        &mut self,
        dst_addr: u16,
        dst_endpoint: u8,
        src_endpoint: u8,
        cluster_id: u16,
        seq: u8,
        response_cmd: u8,
        payload: &[u8],
    ) {
        zcl_dispatch::queue_global_response_inner(
            &mut self.pending_responses,
            dst_addr,
            dst_endpoint,
            src_endpoint,
            cluster_id,
            seq,
            response_cmd,
            payload,
        );
    }

    /// Start (or with `0` stop) local identification on `endpoint`, as if
    /// IdentifyTime had been written to `seconds` — for example from a
    /// product button. Returns `false` when the endpoint has no Identify
    /// server cluster. The time counts down in [`tick`](Self::tick) like a
    /// remotely started identify.
    pub fn start_identify(&mut self, endpoint: u8, seconds: u16) -> bool {
        self.identify_clusters
            .iter_mut()
            .find(|entry| entry.endpoint == endpoint)
            .is_some_and(|entry| {
                entry
                    .cluster
                    .attributes_mut()
                    .set_raw(
                        zigbee_zcl::clusters::identify::ATTR_IDENTIFY_TIME,
                        zigbee_zcl::data_types::ZclValue::U16(seconds),
                    )
                    .is_ok()
            })
    }
}

#[cfg(test)]
mod start_identify_tests {
    use super::ZigbeeDevice;
    use zigbee_mac::mock::MockMac;
    use zigbee_zcl::data_types::ZclValue;

    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x49, 0x44, 0x45, 0x4E, 0x54, 0x30, 0x31];

    fn identify_time(device: &ZigbeeDevice<MockMac>, endpoint: u8) -> Option<ZclValue> {
        let clusters: [crate::ClusterRef<'_>; 0] = [];
        device
            .with_cluster(endpoint, crate::ClusterId::IDENTIFY, &clusters, |cluster| {
                cluster
                    .attributes()
                    .get(zigbee_zcl::AttributeId(0x0000))
                    .cloned()
            })
            .flatten()
    }

    /// A local identify request behaves like a written IdentifyTime and only
    /// reaches an endpoint that declares the Identify server.
    #[test]
    fn start_identify_sets_and_ticks_the_local_identify_time() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, zigbee_zcl::DeviceId(0x0008), |ep| {
                ep.cluster_server(crate::ClusterId::IDENTIFY)
            })
            .endpoint(2, 0x0104, zigbee_zcl::DeviceId(0x000C), |ep| {
                ep.cluster_server(crate::ClusterId::ANALOG_INPUT)
            })
            .build();
        assert!(!device.is_identifying(1));
        assert!(device.start_identify(1, 10));
        assert!(device.is_identifying(1));
        assert_eq!(identify_time(&device, 1), Some(ZclValue::U16(10)));
        device.tick_identify_clusters(4);
        assert_eq!(identify_time(&device, 1), Some(ZclValue::U16(6)));
        assert!(!device.start_identify(2, 10), "no Identify on endpoint 2");
        assert!(!device.start_identify(9, 10), "no endpoint 9");
        assert!(device.start_identify(1, 0));
        assert!(!device.is_identifying(1));
    }
}
